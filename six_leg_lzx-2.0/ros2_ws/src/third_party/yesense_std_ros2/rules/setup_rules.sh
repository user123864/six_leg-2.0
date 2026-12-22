#copy rules file to udev
sudo cp ./99-yesense-serial.rules /etc/udev/rules.d/99-yesense-serial.rules

# 重新加载udev规则
sudo udevadm control --reload-rules
sudo udevadm trigger

# 查看规则是否生效
udevadm info /dev/ttyACM0 | grep -i yesense