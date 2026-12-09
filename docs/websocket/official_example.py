from WooshWebSocketClient import WooshApi
 
 
amr = WooshApi("ws://xxx.xxx.xxx.xxx:xxxx/", debug=False)
 
# print(amr.robot_speak('你好'))
# print(amr.robot_pose_speed())
# print(amr.robot_state())
amr.close()
