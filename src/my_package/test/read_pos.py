# read_pos.py
from dynamixel_sdk import *
PORT="/dev/ttyUSB1"; BAUD=57600; ID=1; PROTOCOL=2.0
ADDR_PRESENT_POSITION = 132  # 4 bytes (little-endian)

port=PortHandler(PORT); packet=PacketHandler(PROTOCOL)
assert port.openPort(); assert port.setBaudRate(BAUD)
pos, rc, err = packet.read4ByteTxRx(port, ID, ADDR_PRESENT_POSITION)
print(f"rc={rc} (0=OK), err={err}, present_position={pos if rc==0 else 'n/a'}")
port.closePort()
