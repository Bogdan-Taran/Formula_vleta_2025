import time
from drone_control_api import Drone
from drone_control_api.pid import PID
import datetime
import math
import websockets

ip = "trackingcam3.local"
port = "1233"


def SearchForArucos():
    # client.setDiod(255.0, 0.0, 0.0)
    # errors = []
    # while len(errors) == 0:
    #     client.setVelXYYaw(0, 0, -0.5)
    #     errors = client.getArucos()
    #     print(errors)
    # client.setVelXYYaw(0, 0, 0)


    # client.setDiod(255.0, 0.0, 0.0)
    # client.setVelXYYaw(0, 0, 0.5)
    # aruco_state = True
    # while aruco_state:
    #     errors = client.getArucos()
    #     if errors:
    #         aruco_state = False
    #         client.setDiod(0, 255, 0)
    #         client.setVelXYYaw(0, 0, 0)

    client.setDiod(255.0, 0.0, 0.0)
    aruco_state = True
    while aruco_state:
        errors = client.getArucos()
        
        if errors and isinstance(errors, list) and len(errors) > 0:
            aruco_state = False
            client.setDiod(0, 255, 0)
            client.setVelXYYaw(0, 0, 0)
            print('Маркер найден')
        else:
            client.setVelXYYaw(0, 0, -0.5)
            print('Поиск маркера')

    


def AvoidAruco(x, y):
    client.setDiod(0.0, 0.0, 255.0)
    client.gotoXYodom(0, y)
    time.sleep(5)


def AvoidArucoAround(x, y, yaw):
    client.setDiod(0.0, 0.0, 255.0)
    client.setVelXYYaw(x, y, yaw)


# def ArucoRegulation():
#     client.setDiod(0.0, 255.0, 0.0)
#     pid_pitch = PID(1.0, 0.002, 0.2)
#     pid_roll = PID(1.0, 0.002, 0.2)
#     pid_yaw = PID(0.6, 0.0, 0.5)

#     distance = 1.0

#     pitch_error = 0.0
#     roll_error = 0.0
#     height_error = 0.0
#     yaw_error = 0.0

#     last_height_regulation_time = 0
#     last_yaw_regulation_time = 0

#     while True:
#         try:
#             errors = client.getArucos()
#             print(errors)
#             if errors:
#                 print(errors)
#                 client.setDiod(0, 255, 0)
#                 # roll_error = errors[0]["pose"]["position"]["x"]
#                 # distance_to_marker = errors[0]["pose"]["position"]["z"]
#                 # height_error = errors[0]["pose"]["position"]["y"]
#                 # yaw_error = -1 * errors[0]["pose"]["orientation"]["z"]

#                 roll_error = errors[0]['pose']['position']['x']
#                 distance_to_marker = errors[0]['pose']['position']['z']
#                 height_error = errors[0]['pose']['position']['y']

#                 yaw_error = errors[0]['pose']['orientation']['z']
#                 pitch_error = distance_to_marker - distance
#                 print(f"Дистанция до маркера: {distance_to_marker}")
#                 current_time = time.time()

#                 delta_time_height = current_time - last_height_regulation_time
#                 delta_time_yaw = current_time - last_yaw_regulation_time

#                 print(height_error)
#                 if abs(height_error) > 0.2 and delta_time_height > 5.0:
#                     print("height correction")
#                     last_height_regulation_time = time.time()

#                 DefaultRegulation(
#                     pitch_error, roll_error, pid_pitch, pid_roll, yaw_error, pid_yaw
#                 )
#                 previous_yaw = yaw_error

#                 if (
#                     abs(height_error) < 0.1
#                     and abs(pitch_error) < 0.15
#                     and abs(roll_error) < 0.15
#                 ):
#                     print("Выравнивание произошло успешно")
#                     sucess_flag = 1
#                     break

#             else:
#                 print("Dont see aruco")
#                 DefaultRegulation(
#                     pitch_error, roll_error, pid_pitch, pid_roll, 0, pid_yaw
#                 )
#                 previous_yaw = yaw_error

#         except KeyboardInterrupt:
#             print("KeyboardInterrupt detected, landing the drone...")
#             break



def ArucoRegulation():
    client.setDiod(0.0, 255.0, 0.0)
    pid_pitch = PID(1.0, 0.002, 0.2)
    pid_roll = PID(1.0, 0.002, 0.2)
    pid_yaw = PID(0.6, 0.0, 0.5)

    distance = 1.0

    pitch_error = 0.0
    roll_error = 0.0
    height_error = 0.0
    yaw_error = 0.0

    last_height_regulation_time = 0
    last_yaw_regulation_time = 0

    while True:
        try:
            errors = client.getArucos()
            print("ARUCO Data:", errors)
            # if errors and isinstance(errors, list) and len(errors) > 0 and isinstance(errors[0], dict):
            if errors and len(errors) > 0:
                aruco_data = errors[0]
                roll_error = aruco_data['pose']['position']['x']
                distance_to_marker = aruco_data['pose']['position']['z']
                height_error = aruco_data['pose']['position']['y']
                yaw_error = aruco_data['pose']['orientation']['z']

                pitch_error = distance_to_marker - distance
                print(f"Дистанция до маркера: {distance_to_marker}")
                current_time = time.time()

                delta_time_height = current_time - last_height_regulation_time
                delta_time_yaw = current_time - last_yaw_regulation_time

                print(height_error)
                if abs(height_error) > 0.2 and delta_time_height > 5.0:
                    print("height correction")
                    last_height_regulation_time = time.time()

                DefaultRegulation(
                    pitch_error, roll_error, pid_pitch, pid_roll, yaw_error, pid_yaw
                )
                previous_yaw = yaw_error

                if (
                    abs(height_error) < 0.1
                    and abs(pitch_error) < 0.15
                    and abs(roll_error) < 0.15
                ):
                    print("Выравнивание произошло успешно")
                    sucess_flag = 1
                    break

            else:
                print("Не вижу Aruco или данные некорректны")
                DefaultRegulation(
                    pitch_error, roll_error, pid_pitch, pid_roll, 0, pid_yaw
                )
                previous_yaw = yaw_error

        except KeyboardInterrupt:
            print("KeyboardInterrupt detected, landing the drone...")
            break




def DefaultRegulation(
    pitch_error, roll_error, pid_p: PID, pid_r: PID, yaw_error, pid_yaw: PID
):

    accuracy = 0.0
    max_pid = 0.8

    if abs(pitch_error) > accuracy:
        pid_p.update_control(pitch_error)
        PID_PITCH = pid_p.get_control()
        PID_PITCH = constrain(PID_PITCH, max_pid)
    else:
        PID_PITCH = 0

    if abs(roll_error) > accuracy:
        pid_r.update_control(roll_error)
        PID_ROLL = pid_r.get_control()
        PID_ROLL = constrain(PID_ROLL, max_pid)
    else:
        PID_ROLL = 0

    if abs(yaw_error) > 0.2:
        pid_yaw.update_control(yaw_error)
        PID_YAW = -pid_yaw.get_control()
        PID_YAW = constrain(PID_YAW, 0.3)

    else:
        PID_YAW = 0

    print(f"PID Control: PITCH={PID_PITCH}, ROLL={PID_ROLL}, YAW = {PID_YAW}")
    client.setVelXYYaw(PID_PITCH, PID_ROLL, 0)


def constrain(value, threshold):
    if value > threshold:
        value = threshold
    if value < -threshold:
        value = -threshold
    return value


def main():
    print("connected?", client.connect(ip, port), "\n")
    print("VelCorrect", client.setVelXYYaw(0, 0, 0), "\n")
    # взлёт
    print("takeoff?", client.takeoff(), "\n")
    time.sleep(7)
    print("setZeroOdomOpticflow?", client.setZeroOdomOpticflow(), "\n")

    # пролёт вперёд
    print("gotoXYodom?", client.gotoXYodom(1.4, 0), "\n")  # 2.6
    SearchForArucos()
    ArucoRegulation()
    print("setZeroOdomOpticflow?", client.setZeroOdomOpticflow(), "\n")

    # пролёт влево
    AvoidAruco(0, 1.3)  # 2.5
    SearchForArucos()
    ArucoRegulation()
    print("setZeroOdomOpticflow?", client.setZeroOdomOpticflow(), "\n")

    # разворот
    AvoidArucoAround(0, 0, math.pi)

    # пролёт вперёд
    print("gotoXYodom?", client.gotoXYodom(1.3, 0), "\n")  # 2.5
    SearchForArucos()
    ArucoRegulation()

    # пролёт влево (лицо к нам)
    AvoidAruco(0, 1)  # 1.2
    SearchForArucos()
    ArucoRegulation()

    # разворот
    AvoidArucoAround(0, 0, math.pi)
    print("setZeroOdomOpticflow?", client.setZeroOdomOpticflow(), "\n")
    # пролёт вперёд
    print("gotoXYodom?", client.gotoXYodom(1, 0), "\n")  # 1.25

    # посадка
    print("boarding?", client.boarding(), "\n")
    print("disconnected?", client.disconnect(), "\n")


client = Drone()
main()
