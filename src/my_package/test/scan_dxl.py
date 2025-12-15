# scan_dxl.py
# pip install dynamixel-sdk してから実行（またはDynamixelSDK/pythonのパスを通す）
from dynamixel_sdk import *  # pip install dynamixel-sdk

PORT = "/dev/ttyUSB1"  # 例：/dev/serial/by-id/... に置き換えてもOK
BAUDS = [57600, 115200, 1000000, 2000000, 3000000, 4000000]  # よく使う候補
PROTOCOL = 2.0  # XL430はprotocol 2.0

port = PortHandler(PORT)
packet = PacketHandler(PROTOCOL)

if not port.openPort():
    print(f"openPort({PORT}) failed")
    exit(1)

found = []
for b in BAUDS:
    if not port.setBaudRate(b):
        print(f"[baud {b}] setBaudRate failed")
        continue
    print(f"\n=== BAUD {b} ===")
    # 実用上 1..20 くらいで十分。必要なら 1..252 に広げる。
    for dxl_id in range(1, 21):
        dxl_model_number, dxl_comm_result, dxl_error = packet.ping(port, dxl_id)
        if dxl_comm_result == COMM_SUCCESS and dxl_error == 0:
            print(f"  -> FOUND: ID={dxl_id} (model={dxl_model_number})")
            found.append((dxl_id, b))
        # エラー出力は静かに：見つかったときだけ表示

if not found:
    print("\nNO DYNAMIXEL FOUND. 配線/電源/ポートを再確認してください。")
else:
    print("\nSUMMARY:")
    for (i, b) in found:
        print(f"  ID={i} @ {b} bps")
