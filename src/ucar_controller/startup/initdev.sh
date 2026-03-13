#!/bin/bash
echo 'KERNEL=="ttyUSB*", ATTRS{devpath}=="2.1", ATTRS{idVendor}=="10c4", ATTRS{idProduct}=="ea60", MODE:="0666", GROUP:="dialout",  SYMLINK+="port2_1"' >  /etc/udev/rules.d/aicar_ports.rules
echo 'KERNEL=="ttyUSB*", ATTRS{devpath}=="2.2", ATTRS{idVendor}=="10c4", ATTRS{idProduct}=="ea60", MODE:="0666", GROUP:="dialout",  SYMLINK+="port2_2"' >> /etc/udev/rules.d/aicar_ports.rules
echo 'KERNEL=="ttyUSB*", ATTRS{devpath}=="2.3", ATTRS{idVendor}=="10c4", ATTRS{idProduct}=="ea60", MODE:="0666", GROUP:="dialout",  SYMLINK+="port2_3"' >> /etc/udev/rules.d/aicar_ports.rules
echo 'KERNEL=="ttyUSB*", ATTRS{devpath}=="2.4", ATTRS{idVendor}=="10c4", ATTRS{idProduct}=="ea60", MODE:="0666", GROUP:="dialout",  SYMLINK+="port2_4"' >> /etc/udev/rules.d/aicar_ports.rules

echo  'KERNEL=="ttyACM*", ATTRS{idVendor}=="0483", ATTRS{idProduct}=="5740", MODE:="0666", GROUP:="dialout",  SYMLINK+="ydlidar"' > /etc/udev/rules.d/ydlidar-V2.rules

echo  'KERNEL=="ttyUSB*", ATTRS{idVendor}=="067b", ATTRS{idProduct}=="2303", MODE:="0666", GROUP:="dialout",  SYMLINK+="ydlidar"' > /etc/udev/rules.d/ydlidar-2303.rules

service udev reload
sleep 2
service udev restart

