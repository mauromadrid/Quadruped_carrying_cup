#!/bin/bash
# runCopy.sh <copy> <log> "<MATLAB code>": rebuild the models of a copy, then run flights in it.
# Never start two of these at the same moment (interfaces.sldd clashes): leave about 90 s.
cd "$1" && "/c/Program Files/MATLAB/R2026a/bin/matlab.exe" -batch "setupProject; compilePlant; walkRun('TROT', 2, 3, 'Controller', 'W', 'Rebuild', 'force', 'Name', 'none'); $3" > "$2" 2>&1
