import math
import time
import serial
from std_msgs.msg import Float32MultiArray, Float32, Float64

import rclpy
from rclpy.node import Node


class wheel_controller(Node):

    ## カメラ名称
    RIGHT_WHEEL_MOTOR = 1
    LEFT_WHEEL_MOTOR = 2
    CAMERA_MOTOR = 3

    ## 機械定数
    wheelRadius = 50 #[mm]
    wheelWidth = 20 #[mm]
    betweenWheelWidth = 300 #[mm]
    pulleyDiameter = 45 #[mm]
    cameraArmHeight = 0.55 #[m]
    rotaryEncoderResolusion = 512 #[palse per rotation]

    def __init__(self):
        super().__init__('wheel_controller')  # ROS2ノード名を設定

        ## 比例係数
        self.straight_coefficient = 0.08
        self.rotate_coefficient = 0.8   

        print('test1')

        ## シリアル通信の設定
        # self.com = "/dev/ttyACM_STM" # 変更するNUCLEO /dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0
        self.com = "/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0" # 変更するNUCLEO        
        self.baudrate = 115200
        self.ser = serial.Serial(port=self.com, baudrate=self.baudrate)

        self.ser.close()
        self.ser = serial.Serial(port=self.com, baudrate=self.baudrate)
        self.ser.reset_input_buffer()
        self.ser.reset_output_buffer()
        self.ser.write((255).to_bytes(1, byteorder="little")) # 台車部の初期化を開始する命令
        self.ser.flush()

        print('test2')

        ## 台車部の初期化完了を待機する処理
        while(True):
            ret = 0
            if(self.ser.readable()):
                ret = self.ser.read(size=2)
                ret = ret.decode('utf-8')
                print('readable')
            if(ret == "1\x00"):
                break

        ## ロボットの動作受付開始
        print("wheel_controller OK")

        # ===== ここから追記（既存コメントは変更していません）=====
        # コマンド処理の多重実行ガードと速度上限
        self._busy = False
        self._max_speed = 0.04  # [m/s]

        ## ROS2サブスクライバ（command_manual.py から受信）
        # data: [speed, x, y]
        self.sub_move_to = self.create_subscription(
            Float32MultiArray, 'mobile_move_to', self.on_move_to, 10
        )
        # data: [speed, theta_deg]
        self.sub_rotate = self.create_subscription(
            Float32MultiArray, 'mobile_rotate', self.on_rotate, 10
        )
        # ===== 追記ここまで =====

        # ===== ここから追記 =====
        # data: [height_mm]
        self.sub_camera_height = self.create_subscription(
            Float32, 'camera_height', self.on_camera_height, 10
        )
        # ===== 追記ここまで =====


                        # ===== ここから追加: 起動時にカメラを330mmへ移動 =====
        # 予想現在位置[mm]の初期化（未初期化だと差分計算で不具合の恐れ）
        self.currentCameraAngle = 0

        target_mm = 330
        # 330mm を実現する入力は 330 / 0.55 = 600
        cmd_val = int(round(target_mm / self.cameraArmHeight))  # -> 600
        time.sleep(3)

        print(f"[camera-init] move camera to {target_mm} mm (cmd={cmd_val})")
        self.TransmitToSTM32(
            0.6,
            _motorSpeed=0.04,
            goStraightFlag=0,
            rotateInPlaceFlag=0,
            shiftCameraAngleFlag=1
        )
        # ===== 追加ここまで =====

    # ===== 追記：受信コールバック =====
    def on_move_to(self, msg: Float32MultiArray):
        """data: [speed, x[m], y[m]]"""
        if self._busy:
            print('前コマンド処理中のため move_to を無視しました。')
            return
        data = list(msg.data)
        if len(data) != 3:
            print(f'move_to: 要素数が不正です: {data}')
            return
        speed, x, y = data[0], data[1], data[2]
        if not self._validate_speed(speed):
            print(f'move_to: 速度が不正です: {speed}')
            return

        print(f'move_to 受付: speed={float(speed):.3f} m/s, x={float(x):.3f} m, y={float(y):.3f} m')
        try:
            self._busy = True
            self.move_to(speed, [x, y])
        finally:
            self._busy = False

    def on_rotate(self, msg: Float32MultiArray):
        """data: [speed, theta_deg]"""
        if self._busy:
            print('前コマンド処理中のため rotate を無視しました。')
            return
        data = list(msg.data)
        if len(data) != 2:
            print(f'rotate: 要素数が不正です: {data}')
            return
        speed, theta_deg = data[0], data[1]
        if not self._validate_speed(speed):
            print(f'rotate: 速度が不正です: {speed}')
            return

        print(f'rotate 受付: speed={float(speed):.3f} m/s, theta={float(theta_deg):.3f} deg')
        try:
            self._busy = True
            self.rotate(speed, theta_deg)
        finally:
            self._busy = False

    def on_camera_height(self, msg: Float32):
        """カメラ高さコマンド [mm] を受け取る"""
        if self._busy:
            print('前コマンド処理中のため camera_height を無視しました。')
            return

        target_mm = float(msg.data)
        # 安全な範囲にクランプ（0〜最大ストローク）
        max_mm = self.cameraArmHeight * 1000.0  # 例: 0.55[m] → 550mm
        target_mm = max(0.0, min(target_mm, max_mm))

        # new_wheel_control 内の実装を読むと、
        # TransmitToSTM32 に渡す _amountOfMovement は
        #   (target_mm / (1000 * cameraArmHeight))
        # にすると、最終的に target_mm[mm] になるようになっている。
        cmd = target_mm / (1000.0 * self.cameraArmHeight)

        print(f'camera_height 受付: target={target_mm:.1f} mm (cmd={cmd:.3f})')

        try:
            self._busy = True
            self.TransmitToSTM32(
                cmd,
                _motorSpeed=0.04,
                goStraightFlag=0,
                rotateInPlaceFlag=0,
                shiftCameraAngleFlag=1,
                _timeout=30
            )
        finally:
            self._busy = False


    def _validate_speed(self, v: float) -> bool:
        try:
            v = float(v)
        except Exception:
            return False
        if v <= 0.0:
            return False
        if v > self._max_speed:
            print(f'警告: 速度 {v:.3f} m/s は上限 {self._max_speed:.3f} m/s を超過。上限で実行します。')
        return True
    # ===== 追記ここまで =====

    ## 各種モータの駆動
    # 特定の位置まで台車を移動させる
    def move_to(self, velocity, point):  
        # point = [x, y]
        #   x: 左(+)/右(-) 方向
        #   y: 前(+)/後(-) 方向（コメントどおり「正面方向が y 軸の正の向き」）
        x, y = float(point[0]), float(point[1])

        eps = 1e-6  # 浮動小数用のしきい値

        # ① 純粋な前後移動（x ≒ 0 のとき）は回転なし
        #    y > 0 → 前進, y < 0 → 後退
        if abs(x) < eps and abs(y) > eps:
            amountOfRotationMovement = 0.0
            amountOfStraightMovement = (
                y - y * self.straight_coefficient
                if abs(y) > self.straight_coefficient
                else y
            )

        # ② 純粋な横移動（元コードの特例: y==0 & x<0）も回転なしのまま残す
        elif abs(y) < eps and x < 0.0:
            amountOfRotationMovement = 0.0
            amountOfStraightMovement = (
                x - x * self.straight_coefficient
                if abs(x) > self.straight_coefficient
                else x
            )

        # ③ それ以外（斜め移動など）は、向き直してから前進（従来どおり）
        else:
            # 注意: atan2 の引数は (x, y) にしている
            amountOfRotationMovement = math.degrees(math.atan2(x, y))
            euclidean_distance = math.sqrt(x * x + y * y)
            amountOfStraightMovement = (
                euclidean_distance - euclidean_distance * self.straight_coefficient
                if euclidean_distance > self.straight_coefficient
                else euclidean_distance
            )

        # 角度指令（その場回転）
        if amountOfRotationMovement != 0:
            _amountOfRotationMovement = amountOfRotationMovement * self.rotate_coefficient
            self.TransmitToSTM32(
                _amountOfRotationMovement,
                _motorSpeed=min(float(velocity), self._max_speed),
                goStraightFlag=0,
                rotateInPlaceFlag=1,
                shiftCameraAngleFlag=0,
            )

        # 直進／後退指令（goStraightFlag=1）
        if amountOfStraightMovement != 0:
            self.TransmitToSTM32(
                amountOfStraightMovement,
                _motorSpeed=min(float(velocity), self._max_speed),
            )


        # print("車輪動作終了")

    # 台車をその場で回転させる
    def rotate(self, velocity,theta):
        if(theta != 0):
            _theta = theta * self.rotate_coefficient
            self.TransmitToSTM32(_theta, _motorSpeed=min(float(velocity), self._max_speed), goStraightFlag=0, rotateInPlaceFlag=1 ,shiftCameraAngleFlag=0)

        # print("車輪動作終了")

    ## STM32への命令送信
    def TransmitToSTM32(self, _amountOfMovement, _motorSpeed = 0.04, goStraightFlag=1, rotateInPlaceFlag=0 ,shiftCameraAngleFlag=0 , _timeout=30):
        if(rotateInPlaceFlag == 0):
            amountOfMovement = int(_amountOfMovement * 1000) # メートルをミリメートルに変換する．小数点（1ミリメートル）以下切り捨て
        elif(rotateInPlaceFlag == 1):
            amountOfMovement = _amountOfMovement*(math.pi/180)
        motorSpeed = int(_motorSpeed * 1000) # m/s を mm/s に変換する．小数点以下切り捨て
        timeout = _timeout * 1000 # 秒をミリ秒に変換する 
        circumferenceOfWheel = 2 * self.wheelRadius * math.pi #タイヤの円周

        # 回転直進カメラ位置変更を決定する変数が二つ以上同時に設定されている場合は終了
        if(goStraightFlag!=0 and rotateInPlaceFlag!=0 and shiftCameraAngleFlag != 0):
            return

        # モータドライバの出力設定
        pwms = [0,0,0,0,0,0]
        if(goStraightFlag >= 1):
            goStraightNumberOfRotation = abs(amountOfMovement)/circumferenceOfWheel # 直進移動時のタイヤ回転数
            rotateInPlaceNumberOfRotation = 0
            neededNumberOfPalse = int(goStraightNumberOfRotation*self.rotaryEncoderResolusion) # 直進時の必要パルス数
            motorName = self.RIGHT_WHEEL_MOTOR
            if(amountOfMovement > 0):
                pwms[0] = motorSpeed
                pwms[2] = motorSpeed
            else:
                pwms[1] = motorSpeed
                pwms[3] = motorSpeed
            # print(f"neededNumberOfPalse {neededNumberOfPalse}")
            print(f"go straight: {_amountOfMovement}m")

        elif(rotateInPlaceFlag >= 1):
            numberOfWheelRotationsPerRobotRotation = ((self.wheelWidth + self.betweenWheelWidth) * math.pi)/(circumferenceOfWheel*2) #[rad] #本体1回転に必要なタイヤ回転数
            goStraightNumberOfRotation = 0
            rotateInPlaceNumberOfRotation = abs(amountOfMovement)/numberOfWheelRotationsPerRobotRotation # 旋回時のタイヤ回転数
            neededNumberOfPalse = int(rotateInPlaceNumberOfRotation*self.rotaryEncoderResolusion) # 旋回時の必要パルス数
            motorName = self.RIGHT_WHEEL_MOTOR
            if(amountOfMovement > 0):
                pwms[1] = motorSpeed
                pwms[2] = motorSpeed
            else:
                pwms[0] = motorSpeed
                pwms[3] = motorSpeed
            # print(f"neededNumberOfPalse {neededNumberOfPalse}")
            print(f"rotate: {_amountOfMovement}deg")

        elif(shiftCameraAngleFlag >= 1):
            amountOfMovement = int(amountOfMovement * self.cameraArmHeight) # 1000-0変数をカメラの目標高さに変換する
            amountOfCameraShiftPerPulleyRotation = self.pulleyDiameter*math.pi
            shiftCameraAngleNumberOfRotation = (amountOfMovement - self.currentCameraAngle)/amountOfCameraShiftPerPulleyRotation # カメラの予想現在位置から目標位置までの変位を計算する
            goStraightNumberOfRotation = 0
            rotateInPlaceNumberOfRotation = 0
            neededNumberOfPalse = int(abs(shiftCameraAngleNumberOfRotation*self.rotaryEncoderResolusion)) # 目標までカメラを移動させたときの総パルス数を計算する
            if(neededNumberOfPalse >= 65536):
                neededNumberOfPalse = 65535
            motorName = self.CAMERA_MOTOR
            if(shiftCameraAngleNumberOfRotation > 0):
                pwms[4] = motorSpeed
            else:
                pwms[5] = motorSpeed
            
            if amountOfMovement == self.currentCameraAngle: # 現在のカメラ位置に移動しようとした場合は何もしない
                print(f"Requested Same Position")
                return
            self.currentCameraAngle = amountOfMovement # 現在の予想カメラ位置を保存する
            
            # print(f"neededNumberOfPalse: {neededNumberOfPalse}")
            print(f"shift camera: {amountOfMovement}mm")

        elif(goStraightFlag == 0 and rotateInPlaceFlag == 0 and shiftCameraAngleFlag == 0):
            return

        transmitDatas = list() # STM32に送信するデータを格納するリスト
        for pwm in pwms:
            transmitDatas.append(pwm) # モータドライバの出力を格納したリストのアペンド
        transmitDatas.append(motorName) # 回転を監視するモータの名称をアペンド 
        transmitDatas.append(neededNumberOfPalse) # 目標の回転数の値をアペンド

        # 送信するリストの中身
        # [pwm1, pwm1, pwm1, pwm1, pwm1, pwm1, motorName, palse_limit]

        # データの送信
        presentTime = time.time_ns()
        for transmitData in transmitDatas: # 8個のデータを送信する
            if (self.ser.is_open==True and self.ser.writable()):
                self.ser.write(transmitData.to_bytes(2, 'little')) # 2バイト，リトルエンディアンで送信 → 16bit
                # print(int(transmitData).to_bytes(2, 'little'))
                time.sleep(0.1)
                while(not self.ser.is_open==True): # 送信可能になるまで待機
                    currentTime = time.time_ns()
                    if currentTime-presentTime > timeout: break # 待機時間がtimeout(nano second)を超えたら終了

        # print(neededNumberOfPalse)

        ## 動作終了まで待機する処理
        while(True):
            if(self.ser.readable()):
                stm32ReturnValue = self.ser.read_until(b"\x00")
                stm32ReturnValueUTF8 = stm32ReturnValue.decode('utf-8')
                if(stm32ReturnValueUTF8 == "Success\x00"):
                    print("Success!!")
                    print(f"stm32ReturnValue = {stm32ReturnValue}")
                    print(f"stm32ReturnValueUTF8 = {stm32ReturnValueUTF8}")
                    #if(shiftCameraAngleFlag >= 1):
                        #self.camera_angle_pub.publish(_amountOfMovement)
                    break
                elif(stm32ReturnValueUTF8 == "ArmReachedLimit\x00"):
                    print("ArmReachedLimit")
                    print(f"stm32ReturnValue = {stm32ReturnValue}")
                    print(f"stm32ReturnValueUTF8 = {stm32ReturnValueUTF8}")
                    #self.camera_angle_pub.publish(0)
                    break
                else:
                    print("false")
                    print(f"stm32ReturnValue = {stm32ReturnValue}")
                    print(f"stm32ReturnValueUTF8 = {stm32ReturnValueUTF8}")
                    break

def main(args=None):
    rclpy.init(args=args)  # ROS2初期化
    oakd_camera_node = wheel_controller()  # ノードのインスタンス化

    try:
        rclpy.spin(oakd_camera_node)  # ノードをスピン（実行）
    except KeyboardInterrupt:
        pass

    oakd_camera_node.destroy_node()
    rclpy.shutdown()  # ROS2終了

if __name__ == '__main__':
    main()  # メイン関数の実行
