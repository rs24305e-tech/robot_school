# write_goal.py
from dynamixel_sdk import *
PORT="/dev/ttyUSB1"; BAUD=57600; ID=1; PROTOCOL=2.0
ADDR_TORQUE_ENABLE=64      # 1byte
ADDR_GOAL_POSITION=116     # 4byte little-endian
ADDR_PRESENT_POSITION=132  # 4byte

port=PortHandler(PORT); packet=PacketHandler(PROTOCOL)
assert port.openPort(); assert port.setBaudRate(BAUD)

# 念のためトルクON
packet.write1ByteTxRx(port, ID, ADDR_TORQUE_ENABLE, 1)

# 大きく中央へ移動（2048 ≒ 180°）
goal=2048
packet.write4ByteTxRx(port, ID, ADDR_GOAL_POSITION, goal)

# 位置を監視
for _ in range(20):
    pos, rc, err = packet.read4ByteTxRx(port, ID, ADDR_PRESENT_POSITION)
    print("pos=", pos, "rc=", rc, "err=", err)
port.closePort()
