#!/usr/bin/env python3

import rospy
import math
import time
import sys
import serial
from std_msgs.msg import Float32MultiArray, Float32, Float64

class wheel_controller():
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
        ## ROSノード立ち上げ
        self.name = "wheel_control"
        T = 1.0
        rospy.init_node(self.name)
        self.rate = rospy.Rate(T)

        ## カメラ制御
        self.camera_angle_sub = rospy.Subscriber("set_camera_angle", Float64, self.camera_angle_sub_callback, queue_size=1)
        self.camera_angle_pub = rospy.Publisher("camera_angle", Float64, queue_size=1)
        self.currentCameraAngle = 0

        ## 台車制御
        self.movile_move_to_sub = rospy.Subscriber("movile_move_to" ,Float32MultiArray, self.movile_move_to_sub_callback , queue_size=1)
        self.movile_rotate_sub = rospy.Subscriber("movile_rotate" ,Float32MultiArray, self.movile_rotate_sub_callback , queue_size=1)

        ## 車輪の回転方向調整
        self.velocity_coefficient = 1.0

        ## 台車・カメラアームの動作状態を伝えるパブリッシャ
        self.wheel_control_busy = rospy.Publisher("wheel_control_busy", Float64, queue_size=1)

        ## controller.pyの初期化完了を知らせるフラグの受け取り
        self.controllerIsAwaken = 0
        self.wheel_controlIsAwakenPublisher = rospy.Publisher("wheel_controlIsAwaken", Float64, queue_size=1)
        self.controllerIsAwakenedSubscriber = rospy.Subscriber("controllerIsAwakened", Float64, self.controllerIsAwaken_callback, queue_size=1)

        ## 比例係数
        self.straight_coefficient = 0.08
        self.rotate_coefficient = 0.8

        ## controller.pyの初期化完了を待つ処理
        while(True):
            if(self.controllerIsAwaken == 1):
                break

        ## シリアル通信の設定
        self.com = "/dev/ttyACM_STM" # 変更するNUCLEO
        self.baudrate = 115200
        self.ser = serial.Serial(port=self.com, baudrate=self.baudrate)
        self.ser.write((255).to_bytes(1, byteorder="little")) # 台車部の初期化を開始する命令

        ## 台車部の初期化完了を待機する処理
        while(True):
            ret = 0
            if(self.ser.readable()):
                ret = self.ser.read(size=2)
                ret = ret.decode('utf-8')
            if(ret == "1\x00"):
                break
        self.wheel_controlIsAwakenPublisher.publish(data=1) # アーム部の初期化が終わったことを知らせる

        ## ロボットの動作受付開始
        print("wheel_controller OK")

    ## サブスクライブ・パブリッシュ通信用のラッパー
    def movile_move_to_sub_callback(self, movile_move_to_datas):
        self.wheel_control_busy.publish(1)
        self.move_to(movile_move_to_datas.data[0], [movile_move_to_datas.data[1], movile_move_to_datas.data[2]])
        self.wheel_control_busy.publish(0)
        
    def movile_rotate_sub_callback(self, movile_rotate_datas):
        self.wheel_control_busy.publish(1)
        self.rotate(movile_rotate_datas.data[0], movile_rotate_datas.data[1])
        self.wheel_control_busy.publish(0)

    def camera_angle_sub_callback(self, camera_angle_data):
        self.wheel_control_busy.publish(1)
        if(0 <= camera_angle_data.data <= 1):
            self.TransmitToSTM32(camera_angle_data.data, goStraightFlag=0, rotateInPlaceFlag=0 ,shiftCameraAngleFlag=1)
        else:
            self.TransmitToSTM32(0, goStraightFlag=0, rotateInPlaceFlag=0 ,shiftCameraAngleFlag=1)
        self.wheel_control_busy.publish(0)

    ## 各種モータの駆動
    # 特定の位置まで台車を移動させる
    def move_to(self, velocity, point): #point=[x,y], ロボットを原点とし，ロボットの正面方向がy軸の正の向きであるxy平面．
        if(point[1]==0 and point[0]<0):
            amountOfRotationMovement=0
            amountOfStraightMovement = point[0]-point[0]*self.straight_coefficient if abs(point[0]) > self.straight_coefficient else point[0] # 移動距離の補正
        else:
            amountOfRotationMovement = math.atan2(point[1], point[0]) * (180/math.pi)
            euclidian_distance = math.sqrt(point[0]*point[0] + point[1]*point[1])
            amountOfStraightMovement = euclidian_distance-euclidian_distance*self.straight_coefficient if abs(euclidian_distance) > self.straight_coefficient else euclidian_distance # 移動距離の補正

        if(amountOfRotationMovement != 0):
            # self.rotate(1, amountOfRotationMovement)
            _amountOfRotationMovement = amountOfRotationMovement * self.rotate_coefficient
            self.TransmitToSTM32(_amountOfRotationMovement, goStraightFlag=0, rotateInPlaceFlag=1 ,shiftCameraAngleFlag=0)

        if(amountOfStraightMovement != 0):
            self.TransmitToSTM32(amountOfStraightMovement)

        # print("車輪動作終了")

    # 台車をその場で回転させる
    def rotate(self, velocity,theta):
        if(theta != 0):
            _theta = theta * self.rotate_coefficient
            self.TransmitToSTM32(_theta, goStraightFlag=0, rotateInPlaceFlag=1 ,shiftCameraAngleFlag=0)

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
        presentTime = time.time_ns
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
                    # print("Success!!")
                    # print(f"stm32ReturnValue = {stm32ReturnValue}")
                    # print(f"stm32ReturnValueUTF8 = {stm32ReturnValueUTF8}")
                    if(shiftCameraAngleFlag >= 1):
                        self.camera_angle_pub.publish(_amountOfMovement)
                    break
                elif(stm32ReturnValueUTF8 == "ArmReachedLimit\x00"):
                    # print("false")
                    # print(f"stm32ReturnValue = {stm32ReturnValue}")
                    # print(f"stm32ReturnValueUTF8 = {stm32ReturnValueUTF8}")
                    self.camera_angle_pub.publish(0)
                    break
                else:
                    # print("false")
                    # print(f"stm32ReturnValue = {stm32ReturnValue}")
                    # print(f"stm32ReturnValueUTF8 = {stm32ReturnValueUTF8}")
                    break

    def controllerIsAwaken_callback(self, data):
        self.controllerIsAwaken = data.data

if __name__ == "__main__":
    wheel_controller()
    rospy.spin()
