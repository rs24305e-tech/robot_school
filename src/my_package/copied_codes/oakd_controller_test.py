#!/usr/bin/env python3

import cv2
import time
import depthai as dai
import numpy as np
import rclpy
from sensor_msgs.msg import Image
from std_msgs.msg import Float64
from cv_bridge import CvBridge

"""

"""


class Oakd:
    def __init__(self, publish_rate=50):
        name = "OAK-D_Controller"
        rospy.init_node(name)
        self.rate = rospy.Rate(publish_rate)
        self.depth_img = rospy.Publisher("depth_img", Image, queue_size=1)
        self.color_img = rospy.Publisher("color_img", Image, queue_size=1)
        self.imageSize = (1280, 720)
        self.start(rate=publish_rate)

    # LR-check is required for depth alignment
    def start(self, extended_disparity=True, subpixel=False, lr_check=True, rate=30):
        """
        # Closer-in minimum depth, disparity range is doubled (from 95 to 190):
        extended_disparity = False
        # Better accuracy for longer distance, fractional disparity 32-levels:
        subpixel = False
        # Better handling for occlusions:
        lr_check = True
        """

        # Create pipeline
        pipeline = dai.Pipeline()
        device = dai.Device()

        # Define source and output
        camRgb = pipeline.create(dai.node.ColorCamera)
        monoLeft = pipeline.create(dai.node.MonoCamera)
        monoRight = pipeline.create(dai.node.MonoCamera)
        depth = pipeline.create(dai.node.StereoDepth)

        xoutRgb = pipeline.create(dai.node.XLinkOut)
        xoutDepth = pipeline.create(dai.node.XLinkOut)

        xoutRgb.setStreamName("rgb")
        xoutDepth.setStreamName("depth")
        
        camRgb.setPreviewSize(self.imageSize)
        camRgb.setInterleaved(False)
        camRgb.setResolution(dai.ColorCameraProperties.SensorResolution.THE_1080_P)
        camRgb.setColorOrder(dai.ColorCameraProperties.ColorOrder.RGB)
        print(f"カラーイメージの解像度：：{camRgb.getResolution()}")
        
        camRgb.setFps(rate)
        # print(f"カラーイメージの解像度：：{camRgb.getSize()}")

        # For now, RGB needs fixed focus to properly align with depth.
        # This value was used during calibration
        try:
            calibData = device.readCalibration2()
            lensPosition = calibData.getLensPosition(dai.CameraBoardSocket.CAM_A)
            if lensPosition:
                camRgb.initialControl.setManualFocus(lensPosition)
        except:
            raise

        monoLeft.setResolution(dai.MonoCameraProperties.SensorResolution.THE_720_P)
        monoLeft.setBoardSocket(dai.CameraBoardSocket.LEFT)
        monoLeft.setFps(rate)
        monoRight.setResolution(dai.MonoCameraProperties.SensorResolution.THE_720_P)
        monoRight.setBoardSocket(dai.CameraBoardSocket.RIGHT)
        monoRight.setFps(rate)

        print(f"デプスイメージの解像度：：{monoLeft.getResolution()}")

        # Create a node that will produce the depth map (using disparity output as it's easier to visualize depth this way)
        depth.setDefaultProfilePreset(dai.node.StereoDepth.PresetMode.HIGH_ACCURACY)
        depth.setDepthAlign(dai.CameraBoardSocket.CAM_A)
        depth.initialConfig.setDisparityShift(20)

        # Options: MEDIAN_OFF, KERNEL_3x3, KERNEL_5x5, KERNEL_7x7 (default)
        # depth.initialConfig.setConfidenceThreshold(200)
        depth.initialConfig.setMedianFilter(dai.StereoDepthProperties.MedianFilter.KERNEL_7x7)
        depth.setRectifyEdgeFillColor(0)
        depth.setLeftRightCheck(lr_check)
        depth.setExtendedDisparity(extended_disparity)
        depth.setSubpixel(subpixel)
        # depth.setOutputSize(self.imageSize[0],self.imageSize[1])

        # Linking
        camRgb.preview.link(xoutRgb.input)

        monoLeft.out.link(depth.left)
        monoRight.out.link(depth.right)
        depth.depth.link(xoutDepth.input)

        # camRgb.setMeshSource(dai.CameraProperties.WarpMeshSource.CALIBRATION)

        # Connect to device and start pipeline
        with device:
            device.startPipeline(pipeline)

            print('Connected cameras:', device.getConnectedCameras())
            # Print out usb speed
            print('Usb speed:', device.getUsbSpeed().name)
            # Bootloader version
            if device.getBootloaderVersion() is not None:
                print('Bootloader version:', device.getBootloaderVersion())
            # Device name
            print('Device name:', device.getDeviceName())

            # Output queue will be used to get the rgb frames from the output defined above
            qRgb = device.getOutputQueue(name="rgb", maxSize=8, blocking=False)
            qDepth = device.getOutputQueue(name="depth", maxSize=8, blocking=False)

            while True:
                inRgb = qRgb.get()  # blocking call, will wait until a new data has arrived
                inDepth = qDepth.get()  # blocking call, will wait until a new data has arrived

                rgb_frame = inRgb.getCvFrame()
                depth_frame = inDepth.getFrame()

                bridge = CvBridge()
                rgb_msg = bridge.cv2_to_imgmsg(rgb_frame, encoding="bgr8")
                depth_msg = bridge.cv2_to_imgmsg(depth_frame, encoding="16UC1")
                self.color_img.publish(rgb_msg)
                self.depth_img.publish(depth_msg)

                # cv2.imshow("rgb_frame", cv2.resize(rgb_frame, (640, 320)))
                # cv2.imshow("depth_frame", cv2.resize(depth_frame, (640, 320)))
                # cv2.waitKey(1)
                # print(f"rgb_frame: {rgb_frame.shape}")
                # print(f"depth_frame: ", {depth_frame.shape})

                time.sleep(1/rate)


if __name__ == "__main__":
    Oakd(publish_rate=30)
    rospy.spin()
