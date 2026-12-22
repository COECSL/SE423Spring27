cd /home/pi/c2prog_RPI4
./Reset_F28379D.sh
./SetF28379D_SCI_Boot.sh
./c2p-cli load --port=/dev/ttyUSB0 --print-progress labstarter_CLA2_ver2.ehx
./Reset_F28379D.sh

