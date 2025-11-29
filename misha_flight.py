import time
from telnetlib import TN3270E

import drone_control_api
import websockets
import cv2
import numpy
from drone_control_api import Drone
from threading import Thread
from time import sleep
import math


ip = "trackingcam3.local"
port = "1233"

client = Drone()

disconnected=False


# def tred():
#     with open("DATA.txt", "w") as file:
#         count=1
#         while not disconnected:
#             file.write(str(client.getCameraPoseAruco()) + "<=camerapos | cords =>" + str(client.getOdomOpticflow() + "| count="+str(count)+"\n"))
#
#             cv2.imwrite("TEST/"+str(count)+".png", client.getImage())
#             sleep(1)
#             count+=1
#
#
# tread = Thread(target=tred)
count=1
# def h():
#     global count
#     with open("DATA.txt", "w") as file:
#         file.write(str(client.getCameraPoseAruco()) + "<=camerapos | cords =>" + str(client.getOdomOpticflow()) + "| count=" + str(count) + "\n")
#
#         cv2.imwrite("TEST/" + str(count) + ".png", client.getImage())
#         count+=1

vel=1
delta=0.05

def custGetXY(id):
    

    return dx, dy

def custGOTO(x, y, id):
    global vel, delta, count
    arr = client.getArucos()
    dx, dy = custGetXY(id)
    while not (abs(dx)<delta and abs(dy)<delta):
        arr = client.getArucos()
        dx=(x-arr[0])
        dy=(y-arr[1])
        dist=math.sqrt(dx2+dy2)
        if dist<1:
            client.setVelXY(0,0)
            client.gotoXYodom(x, y)
        else:
            client.setVelXY((dx/dist)*vel, (dy/dist)*vel)
        time.sleep(0.05)
    client.setVelXY(0, 0)
    client.gotoXYodom(x, y)
    count+=1

client.connect(ip, port)

client.takeoff()
time.sleep(15)
print("flew up")
client.setZeroOdomOpticflow()

# tread.start()
client.custGOTO(0.5, 0, 22)
client.setYaw(0, 0, -math.pi)
time.sleep(5)
client.custGOTO(2.8, 0, 25)
client.custGOTO(0.5, 0, 25)
client.setYaw(0, 0, -math.pi)
time.sleep(5)
client.custGOTO(1.35, 0, 14)
client.custGOTO(0.5, 0)
# ##SAASASASASSAASSASSSS
# client.custGOTO(-1.25, 0)
# client.custGOTO(0, 1.2)
# client.custGOTO(2.5, 0)
# client.custGOTO(0, -2.53)
# client.custGOTO(-2.6, 0)





client.boarding()


s=input()
if s=="da":
    client.takeoff()
    client.setHeight(2)
    time.sleep(2)
    custGOTO(3,3)
    time.sleep(1)
    custGOTO(0, 0)
    client.boarding()

client.disconnect()