# set_return_level.py
from dynamixel_sdk import *  # pip install dynamixel-sdk

PORT = "/dev/ttyUSB1"        # 必要なら by-id の安定パスに置き換え可
BAUD = 57600
DXL_ID = 1
PROTOCOL = 2.0

# ===== XL430 Control Table (Protocol 2.0) =====
ADDR_STATUS_RETURN_LEVEL = 68   # 1 byte: 0=Ping only, 1=Read, 2=Read/Write
ADDR_REBOOT               = 64   # Reboot instruction (SDKのreboot関数でもOK)

port = PortHandler(PORT)
packet = PacketHandler(PROTOCOL)

assert port.openPort(),  "openPort failed"
assert port.setBaudRate(BAUD), f"setBaudRate({BAUD}) failed"

# 現在値の読出し（エラーなら無視）
srl, rc, err = packet.read1ByteTxRx(port, DXL_ID, ADDR_STATUS_RETURN_LEVEL)
print(f"Current Status Return Level read: rc={rc}, err={err}, value={srl if rc==0 else 'n/a'}")

# 2 (= Read/Write に返信) を書き込み
rc, err = packet.write1ByteTxRx(port, DXL_ID, ADDR_STATUS_RETURN_LEVEL, 2)
print(f"Write SRL=2: rc={rc}, err={err}")

# 念のため Reboot（なくても反映されますが、確実性重視）
rc, err = packet.reboot(port, DXL_ID)
print(f"Reboot: rc={rc}, err={err}")
port.closePort()
print("Done. Try your ROS2 node again.")
