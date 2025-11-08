import cv2 as cv
import rospy
from sensor_msgs.msg import Image
from cv_bridge import CvBridge, CvBridgeError



 
# 检测人脸并绘制人脸bounding box
def getFaceBox(net, frame, conf_threshold=0.7):
    frameOpencvDnn = frame.copy()
    frameHeight = frameOpencvDnn.shape[0]  # 高就是矩阵有多少行
    frameWidth = frameOpencvDnn.shape[1]  # 宽就是矩阵有多少列
    blob = cv.dnn.blobFromImage(frameOpencvDnn, 1.0, (300, 300), [104, 117, 123], True, False)
    #  blobFromImage(image[, scalefactor[, size[, mean[, swapRB[, crop[, ddepth]]]]]]) -> retval  返回值   # swapRB是交换第一个和最后一个通道   返回按NCHW尺寸顺序排列的4 Mat值
    net.setInput(blob)
    detections = net.forward()  # 网络进行前向传播，检测人脸
    bboxes = []
    for i in range(detections.shape[2]):
        confidence = detections[0, 0, i, 2]
        if confidence > conf_threshold:
            x1 = int(detections[0, 0, i, 3] * frameWidth)
            y1 = int(detections[0, 0, i, 4] * frameHeight)
            x2 = int(detections[0, 0, i, 5] * frameWidth)
            y2 = int(detections[0, 0, i, 6] * frameHeight)
            bboxes.append([x1, y1, x2, y2])  # bounding box 的坐标
            cv.rectangle(frameOpencvDnn, (x1, y1), (x2, y2), (0, 255, 0), int(round(frameHeight / 150)),
                         8)  # rectangle(img, pt1, pt2, color[, thickness[, lineType[, shift]]]) -> img
    return frameOpencvDnn, bboxes


def main(CMDcontrol):
    bridge = CvBridge()

    # 网络模型  和  预训练模型
    faceProto = "age_gender/opencv_face_detector.pbtxt"
    faceModel = "age_gender/opencv_face_detector_uint8.pb"
    
    ageProto = "age_gender/age_deploy.prototxt"
    ageModel = "age_gender/age_net.caffemodel"
    
    genderProto = "age_gender/gender_deploy.prototxt"
    genderModel = "age_gender/gender_net.caffemodel"
    
    # 模型均值
    MODEL_MEAN_VALUES = (78.4263377603, 87.7689143744, 114.895847746)
    genderList = ['Male', 'Female']
    
    # 加载网络
    ageNet = cv.dnn.readNet(ageModel, ageProto)
    genderNet = cv.dnn.readNet(genderModel, genderProto)
    # 人脸检测的网络和模型
    faceNet = cv.dnn.readNet(faceModel, faceProto)
    
    # 打开一个视频文件或一张图片或一个摄像头
    img_cv = rospy.wait_for_message('/usb_cam_head/image_raw', Image)
    img_cv = bridge.imgmsg_to_cv2(img_cv, "bgr8")
    # cv2.imwrite('./opencv.jpg', img_cv)

    padding = 20

    frame = cv.flip(img_cv, 1)

    frameFace, bboxes = getFaceBox(faceNet, frame)
    if not bboxes:
        print("No face Detected")

    for bbox in bboxes:
        # print(bbox)   # 取出box框住的脸部进行检测,返回的是脸部图片
        face = frame[max(0, bbox[1] - padding):min(bbox[3] + padding, frame.shape[0] - 1),
                max(0, bbox[0] - padding):min(bbox[2] + padding, frame.shape[1] - 1)]

        blob = cv.dnn.blobFromImage(face, 1.0, (227, 227), MODEL_MEAN_VALUES, swapRB=False)

        genderNet.setInput(blob)   # blob输入网络进行性别的检测
        genderPreds = genderNet.forward()   # 性别检测进行前向传播
        
        gender = genderList[genderPreds[0].argmax()]   # 分类  返回性别类型
        # print("gender = ",gender)
        if gender == "Male":
            CMDcontrol.action_append("play_hello_sir")
            CMDcontrol.action_append("背手鞠躬")
        elif gender == "Female":
            CMDcontrol.action_append("play_hello_Ladies")
            CMDcontrol.action_append("飞吻")

 

if __name__ == "__main__":
    rospy.init_node("opencv")