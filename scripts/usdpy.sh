#!/bin/bash
# Запуск python с библиотекой pxr из Isaac Sim 6.2 без запуска самого симулятора
U=$(ls -d ~/isaacsim62/lib/python3.12/site-packages/isaacsim/extscache/omni.usd.libs-* | head -1)
PYTHONPATH=$U LD_LIBRARY_PATH=$U/bin:$U/lib exec ~/isaacsim62/bin/python "$@"
