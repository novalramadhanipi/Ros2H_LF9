#!/usr/bin/env bash
# masuk container yang sudah kebuka di terminal lain
docker exec -it lf_humble bash -c 'source /opt/ros/humble/setup.bash; [ -f /ws/install/setup.bash ] && source /ws/install/setup.bash; cd /ws; exec bash'
