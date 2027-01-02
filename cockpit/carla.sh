#!/usr/bin/env bash
# In the container: carla.sh MAP, CARLA 0.9.15 with pictures and without a window, until it ends or is stopped.
d=$HOME/.config/Epic/CarlaUE4/Saved/Config/LinuxNoEditor; mkdir -p "$d"
printf '[/Script/EngineSettings.GameMapsSettings]\nGameDefaultMap=/Game/Carla/Maps/%s.%s\nServerDefaultMap=/Game/Carla/Maps/%s.%s\n' "$1" "$1" "$1" "$1" >"$d/Engine.ini"
cd /tmp
LD_LIBRARY_PATH=/gfx exec /carla/CarlaUE4/Binaries/Linux/CarlaUE4-Linux-Shipping CarlaUE4 -RenderOffScreen -quality-level=Epic -nosound -carla-rpc-port=2000 >/out/carla.log 2>&1
