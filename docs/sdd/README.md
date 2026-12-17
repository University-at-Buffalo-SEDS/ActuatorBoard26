# ActuatorBoard26 firmware design

This Software Design Document describes the firmware at `f2e1b5845267`. Timing values come from the source and build defaults. They have not been measured on hardware.

[Read the PDF](../ActuatorBoard26-SDD.pdf) · [Download the Overleaf project](../ActuatorBoard26-SDD-Overleaf.zip)

Edit `sections/` for the write-up and `figures/` for TikZ diagrams. Update the firmware revision in `sections/guide.tex` and this file when refreshing the design. To use Overleaf, upload the ZIP as a new project and select XeLaTeX and `main.tex`.

## Rebuild both deliverables

From this directory with TeX Live and zip installed, run

```sh
latexmk -xelatex -interaction=nonstopmode -halt-on-error -outdir=build main.tex
cp build/main.pdf ../ActuatorBoard26-SDD.pdf
zip -FS ../ActuatorBoard26-SDD-Overleaf.zip main.tex metadata.tex layout.tex ubseds-brand.sty README.md assets/README.md assets/ubseds-logo.png sections/*.tex figures/*.tex
```

## Host checks

From the firmware repository root, run

```sh
cd tests
python3 -B -m unittest test_igniter_sense
```

1 selected host checks passed. Recheck the configuration and timing on the target before treating these values as measured performance.

On this macOS host the test required a temporary in-memory substitution of `detect_leaks=0` for `detect_leaks=1`. Native, AddressSanitizer and undefined-behavior checks ran. Leak detection remains unverified. The command above runs the unmodified test.
