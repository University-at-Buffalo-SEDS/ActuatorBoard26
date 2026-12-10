"""Execute the production igniter GPIO gate; no physical load/key-switch claim."""
from pathlib import Path
import re
import shutil
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]

HAL = '''
#pragma once
#include <stdint.h>
typedef struct { unsigned id; } GPIO_TypeDef;
typedef enum { GPIO_PIN_RESET=0, GPIO_PIN_SET=1 } GPIO_PinState;
void HAL_GPIO_WritePin(GPIO_TypeDef *, uint16_t, GPIO_PinState);
GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *, uint16_t);
'''


def function(source, name):
    start = re.search(r'(?m)^static [^;\n]*\b' + name + r'\([^;{]*\{', source).start()
    if source[start:source.index('\n', start)].rstrip().endswith('}'):
        return source[start:source.index('\n', start)]
    return source[start:source.index('\n}', start) + 2]


LAUNCH = r"""
#include <assert.h>
#include <string.h>
#include "igniter_driver.h"
typedef unsigned long ULONG;
#define TX_TIMER_TICKS_PER_SECOND 1000U
static GPIO_TypeDef enable_port={1},fault_port={2};
static GPIO_PinState enabled,fault;static unsigned fault_reads;
void HAL_GPIO_WritePin(GPIO_TypeDef *port,uint16_t pin,GPIO_PinState state) {
    assert(port==&enable_port && pin==(1u<<7));enabled=state;
}
GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *port,uint16_t pin) {
    assert(port==&fault_port && pin==(1u<<3));fault_reads++;return fault;
}
static igniter_t igniter={.en_port=&enable_port,.en_pin=1u<<7,.fault_port=&fault_port,.fault_pin=1u<<3};
static ULONG ticks;static ULONG tx_time_get(void){return ticks;}
static uint8_t g_igniter_on,g_launch_sequence_active,g_launch_sequence_igniter_started,g_launch_sequence_holdoff_active;
static struct{uint64_t source_utc;}g_launch_owner={42};static unsigned cancelled;
static int launch_link_igniter_on_locked(uint64_t stamp){assert(stamp==42);return !cancelled;}
static ULONG g_launch_sequence_igniter_start_ticks,g_launch_sequence_igniter_stop_ticks,g_launch_sequence_holdoff_start_ticks;
PRODUCTION
/* Returns nothing: the igniter is on from 5 s to 15 s after the press and at no other time. */
static void launch(unsigned low_from,unsigned low_until) {
    g_launch_sequence_active=1U;g_launch_sequence_igniter_started=0U;
    const ULONG press=ticks;g_launch_sequence_igniter_start_ticks=press+5000U;
    for(unsigned t=0;t<120000U;t++,ticks++) {
        fault=t>=low_from&&t<low_until?GPIO_PIN_RESET:GPIO_PIN_SET;
        service_launch_sequence_locked(0);
        assert((enabled==GPIO_PIN_SET)==(t>=5000U&&t<15000U));
        assert(g_igniter_on==(enabled==GPIO_PIN_SET));
    }
    assert(!g_launch_sequence_active&&!g_launch_sequence_holdoff_active&&!fault_reads);
}
int main(void) {
    igniterInit(&igniter);
    launch(0,0);          /* pin never low */
    launch(0,120000);     /* low the whole time */
    launch(0,60000);      /* high again long after the launch */
    launch(4000,5001);launch(5001,15001);launch(14999,60000);
    /* Cancelled before it was due: never on. */
    cancelled=1U;g_launch_sequence_active=1U;g_launch_sequence_igniter_start_ticks=ticks+10U;
    for(unsigned t=0;t<20000U;t++,ticks++){service_launch_sequence_locked(0);assert(enabled==GPIO_PIN_RESET);}
    assert(!g_launch_sequence_active);
    /* The button keeps its check. */
    fault=GPIO_PIN_RESET;assert(!igniter_on()&&enabled==GPIO_PIN_RESET&&!g_igniter_on);
    fault=GPIO_PIN_SET;assert(igniter_on()&&enabled==GPIO_PIN_SET&&g_igniter_on);igniter_off();
    return 0;
}
"""


@unittest.skipUnless(shutil.which('cc'), 'Host C compiler required')
class IgniterFaultGateTests(unittest.TestCase):
    def test_fault_low_rejects_enable_high_enables_and_off_always_resets(self):
        with tempfile.TemporaryDirectory(prefix='igniter-driver-contract-') as directory:
            temp = Path(directory)
            (temp/'stm32g4xx_hal.h').write_text(HAL)
            (temp/'contract.c').write_text('''
#include <assert.h>
#include "igniter_driver.h"
static GPIO_TypeDef enable_port={1},fault_port={2};
static unsigned writes;
static GPIO_PinState enabled=GPIO_PIN_SET,fault=GPIO_PIN_RESET;
void HAL_GPIO_WritePin(GPIO_TypeDef *port,uint16_t pin,GPIO_PinState state) {
    assert(port==&enable_port && pin==(1u<<7));
    writes++;enabled=state;
}
GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *port,uint16_t pin) {
    assert(port==&fault_port && pin==(1u<<3));return fault;
}
int main(void) {
    igniter_t device={.en_port=&enable_port,.en_pin=1u<<7,
        .fault_port=&fault_port,.fault_pin=1u<<3};
    igniterInit(&device);assert(writes==1 && enabled==GPIO_PIN_RESET);
    writes=0;assert(igniterFault(&device));
    assert(igniterOn(&device)==-1 && writes==0 && enabled==GPIO_PIN_RESET);
    fault=GPIO_PIN_SET;assert(!igniterFault(&device));
    assert(igniterOn(&device)==0 && writes==1 && enabled==GPIO_PIN_SET);
    // Fault gates a subsequent On call; this function is not an autonomous cutoff.
    fault=GPIO_PIN_RESET;writes=0;
    assert(igniterOn(&device)==-1 && writes==0);
    igniterOff(&device);assert(writes==1 && enabled==GPIO_PIN_RESET);
    fault=GPIO_PIN_SET;writes=0;igniterOff(&device);
    assert(writes==1 && enabled==GPIO_PIN_RESET);
    return 0;
}
''')
            binary=temp/'igniter-contract'
            subprocess.run(['cc','-std=c11','-Wall','-Wextra','-Werror',
                            '-I',str(temp),'-I',str(ROOT/'Drivers/spark_stuff'),
                            str(ROOT/'Drivers/spark_stuff/igniter_driver.c'),
                            str(temp/'contract.c'),'-o',str(binary)],check=True)
            subprocess.run([str(binary)],check=True)

    def test_a_launch_switches_the_igniter_on_and_off_in_time_whatever_the_fault_pin_says(self):
        main = (ROOT/'Core/Src/main_task.c').read_text()
        defines = '\n'.join(re.findall(r'(?m)^#define LAUNCH_SEQUENCE_\w+ +\w+', main))
        names = ('ms_to_ticks', 'igniter_on', 'igniter_off', 'service_launch_sequence_locked')
        with tempfile.TemporaryDirectory(prefix='igniter-launch-') as directory:
            temp = Path(directory)
            (temp/'stm32g4xx_hal.h').write_text(HAL)
            (temp/'launch.c').write_text(LAUNCH.replace('PRODUCTION', defines + '\n' + '\n'.join(function(main, n) for n in names)))
            binary = temp/'launch'
            subprocess.run(['cc', '-std=gnu11', '-Wall', '-Wextra', '-Werror', '-I', str(temp), '-I', str(ROOT/'Drivers/spark_stuff'),
                            str(ROOT/'Drivers/spark_stuff/igniter_driver.c'), str(temp/'launch.c'), '-o', str(binary)], check=True)
            subprocess.run([str(binary)], check=True)
