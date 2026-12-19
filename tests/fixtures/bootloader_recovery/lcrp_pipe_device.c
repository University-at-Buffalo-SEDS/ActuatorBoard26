/*
 * The ActuationBoard bootloader's recovery stack on the host: LaunchCore's
 * recovery_lcrp.c / recovery_install.c built with Bootloader/launchcore_config.h,
 * over the board's own storage driver (Bootloader/storage_internal_flash.c)
 * and flash layout. Only the byte link differs: stdin/stdout instead of UART4
 * (transport_harness.c covers the UART4 hooks).
 *
 *   lcrp_pipe_device <flash-file> [--request-recovery]
 *
 * <flash-file> is the 512 KiB internal flash image, mapped at 0x08000000; it
 * is created erased when empty and persists across runs like real flash, so a
 * later run sees what an interrupted one left behind. --request-recovery first
 * sets the metadata recovery request the application uses to enter recovery.
 * FINISH/RESET exit 0 after the response and print
 * "reset pending_slot=<n> recovery_requested=<0|1>" on stderr. EOF exits 4.
 */
#define _GNU_SOURCE
#include "board_config.h"
#include "launchcore/metadata.h"
#include "launchcore/recovery_lcrp.h"
#include "launchcore/storage.h"
#include "stm32g4xx_hal.h"
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#if !LAUNCHCORE_RECOVERY_LCRP || LAUNCHCORE_LCRP_WRITE_ALIGN != 8u
#error "build with -DLAUNCHCORE_CONFIG_FILE=\"launchcore_config.h\""
#endif

extern const launchcore_storage_driver_t launchcore_board_storage_driver;

#if LAUNCHCORE_THERMAL
#include "launchcore/thermal.h"
/* LCRP holds the bootloader's thermal pauses off while the link is busy
 * (LaunchCore 3.5.0). No governor runs on the host: the calls only link. */
void launchcore_thermal_boot_link_active(void) {}
void launchcore_thermal_boot_link_quiet(void) {}
#endif

static uint8_t *flash;
static int unlocked;

static uint8_t *cell(uint32_t address)
{
    return flash + (address - LAUNCHCORE_INTERNAL_FLASH_BASE);
}

HAL_StatusTypeDef HAL_FLASH_Unlock(void)
{
    unlocked = 1;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_FLASH_Lock(void)
{
    unlocked = 0;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_FLASHEx_Erase(FLASH_EraseInitTypeDef *erase, uint32_t *page_error)
{
    if (!unlocked || erase->Banks != FLASH_BANK_1 || erase->NbPages != 1u ||
        erase->Page >= LAUNCHCORE_INTERNAL_FLASH_SIZE / FLASH_PAGE_SIZE) {
        *page_error = erase->Page;
        return HAL_ERROR;
    }
    memset(cell(FLASH_BASE + erase->Page * FLASH_PAGE_SIZE), 0xFF, FLASH_PAGE_SIZE);
    return HAL_OK;
}

HAL_StatusTypeDef HAL_FLASH_Program(uint32_t type, uint32_t address, uint64_t data)
{
    static const uint8_t erased[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
    if (!unlocked || type != FLASH_TYPEPROGRAM_DOUBLEWORD || (address & 7u) != 0u ||
        address < LAUNCHCORE_INTERNAL_FLASH_BASE + LAUNCHCORE_BOOTLOADER_SIZE ||
        address - LAUNCHCORE_INTERNAL_FLASH_BASE > LAUNCHCORE_INTERNAL_FLASH_SIZE - 8u ||
        memcmp(cell(address), erased, sizeof(erased)) != 0) {
        return HAL_ERROR; /* PROGERR: G4 double words are written once per erase */
    }
    memcpy(cell(address), &data, sizeof(data));
    return HAL_OK;
}

static bool pipe_read_byte(uint8_t *byte, uint32_t timeout_ms)
{
    struct pollfd fd = {.fd = STDIN_FILENO, .events = POLLIN};
    int ready = poll(&fd, 1, (int)timeout_ms);
    if (ready <= 0) return false;
    ssize_t n = read(STDIN_FILENO, byte, 1);
    if (n == 1) return true;
    if (n < 0 && errno == EINTR) return false;
    exit(4);
}

static void pipe_write(const uint8_t *data, size_t len)
{
    while (len > 0u) {
        ssize_t n = write(STDOUT_FILENO, data, len);
        if (n < 0) {
            if (errno == EINTR) continue;
            exit(5);
        }
        data += n;
        len -= (size_t)n;
    }
}

static uint32_t pipe_now_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint32_t)((uint64_t)ts.tv_sec * 1000u + (uint64_t)ts.tv_nsec / 1000000u);
}

static void pipe_reset(void)
{
    launchcore_metadata_t md;
    launchcore_metadata_init_default(&md);
    (void)launchcore_metadata_read_latest(&md);
    fprintf(stderr, "reset pending_slot=%u recovery_requested=%u\n", (unsigned int)md.pending_slot,
            (md.flags & LAUNCHCORE_METADATA_FLAG_RECOVERY_REQUESTED) != 0u ? 1u : 0u);
    if (msync(flash, LAUNCHCORE_INTERNAL_FLASH_SIZE, MS_SYNC) != 0) exit(7);
    exit(0);
}

static const launchcore_lcrp_port_t pipe_port = {
    .read_byte = pipe_read_byte,
    .write = pipe_write,
    .now_ms = pipe_now_ms,
    .system_reset = pipe_reset,
};

const launchcore_lcrp_port_t *launchcore_lcrp_board_port(void)
{
    return &pipe_port;
}

static int map_flash(const char *path)
{
    int fd = open(path, O_RDWR | O_CREAT, 0600);
    struct stat st;
    if (fd < 0 || fstat(fd, &st) != 0) return -1;
    bool fresh = st.st_size == 0;
    if (ftruncate(fd, LAUNCHCORE_INTERNAL_FLASH_SIZE) != 0) return -1;
    void *at = mmap((void *)(uintptr_t)LAUNCHCORE_INTERNAL_FLASH_BASE, LAUNCHCORE_INTERNAL_FLASH_SIZE,
                    PROT_READ | PROT_WRITE, MAP_SHARED | MAP_FIXED_NOREPLACE, fd, 0);
    close(fd);
    if (at != (void *)(uintptr_t)LAUNCHCORE_INTERNAL_FLASH_BASE) return -1;
    flash = at;
    if (fresh) memset(flash, 0xFF, LAUNCHCORE_INTERNAL_FLASH_SIZE);
    return 0;
}

int main(int argc, char **argv)
{
    if (argc < 2 || map_flash(argv[1]) != 0) return 2;
    launchcore_storage_set_driver(&launchcore_board_storage_driver);
    if (launchcore_storage_init() != LAUNCHCORE_STORAGE_OK) return 2;
    if (argc > 2 && strcmp(argv[2], "--request-recovery") == 0) {
        launchcore_metadata_t md;
        launchcore_metadata_init_default(&md);
        (void)launchcore_metadata_read_latest(&md);
        md.flags |= LAUNCHCORE_METADATA_FLAG_RECOVERY_REQUESTED;
        if (launchcore_metadata_commit(&md) != LAUNCHCORE_METADATA_OK) return 2;
    }
    launchcore_recovery_run();
    return 6;
}
