#!/usr/bin/env python3
# coding:utf-8

import time
import rospy
import threading
import face_identification
import action_task
import turn_over_barrier
import flammable
import box
import sys

sys.path.append("/home/lemon/catkin_ws/src/aelos_smart_ros")
from leju import *

TIME_SKIP_AFTER_ACTION = 1.5
RATE_SCAN_KEY_TIME = 0.5

# elif key == 206:
# # female X
# CMD.action_append("play_hello_Ladies")
# CMD.action_append("飞吻")
# elif key == 207:
# # male Y
# CMD.action_append("play_hello_sir")
# CMD.action_append("背手鞠躬")


class CMDcontrol:
    now_key = 0
    key = 0
    act_fin_time = 0

    def scan_key(self):
        while not rospy.is_shutdown():
            self.now_key = get_key.key()
            if self.now_key != 0 and self.key != self.now_key:
                delta_time = time.time() - self.act_fin_time
                if delta_time < TIME_SKIP_AFTER_ACTION:
                    continue
                self.key = self.now_key
            time.sleep(RATE_SCAN_KEY_TIME)

    def get_key(self):
        return self.key

    def action_append(self, act_name):
        base_action.action(act_name)


def main():
    CMD = CMDcontrol()
    keyScanner_thread = threading.Thread(target=CMD.scan_key, daemon=True)
    keyScanner_thread.start()

    while not rospy.is_shutdown():
        try:
            key = CMD.get_key()
            if key != 0:
                if key == 196:   # 2
                    # 左微调
                    CMD.action_append("stand000L")
                elif key == 194:  #4
                    # 右微调
                    CMD.action_append("stand000R")
                elif key == 197:  # X
                    # 组合任务
                    action_task.main(CMD)
                elif key == 198:  # Y
                    # 拆除易燃物
                    flammable.dismantler(CMD)
                    
                    
                elif key == 199:  # A
                    # 人脸识别
                    CMDcontrol.action_append("fastStep07")
                    face_identification.main(CMD)


                elif key == 200:  # B 
                    # 抱箱子 中间
                    box.main(CMD,0)
                elif key == 193:  # 1
                    # 抱箱子 左边
                    box.main(CMD,1)
                elif key == 195:  # 3
                    # 抱箱子 右边
                    box.main(CMD,2)

                elif key == 244:  # RB
                    # 翻越障碍
                    CMD.action_append("fy9")
                    # turn_over_barrier.barrier(CMD)
                elif key == 243:  # LB
                    # 反面复活pro
                    CMD.action_append("反面复活pro")
                elif key == 245:  # LT
                    # 正面复活1pro
                    CMD.action_append("正面复活1pro")
                

                CMD.act_fin_time = time.time()
                CMD.key = 0
            time.sleep(RATE_SCAN_KEY_TIME)
        except Exception as e:
            print(e)


if __name__ == '__main__':
    rospy.init_node('CMDcontrol')
    main()

