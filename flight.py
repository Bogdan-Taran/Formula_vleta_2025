import time
from drone_control_api import Drone
from drone_control_api.pid import PID
import datetime
import math
import websockets

ip = "trackingcam3.local"
port = "1233"


def SearchForArucos(target_id):
    client.setDiod(255.0, 0.0, 0.0)  
    aruco_state = True
    while aruco_state:
        errors = client.getArucos()
        print("ARUCO Data:", errors)
        if isinstance(errors, list): 
            for marker in errors:
                if isinstance(marker, dict) and marker.get('id') == target_id:
                    print(f"Найден маркер с ID={target_id}")
                    client.setDiod(0, 255, 0) 
                    client.setVelXYYaw(0, 0, 0)
                    aruco_state = False
                    return marker
        else:
            print("Не найдено ни одного маркера или ошибка данных")
        client.setVelXYYaw(0, 0, -0.5)
        time.sleep(0.1)
    return None
    


def AvoidAruco(x, y):
    client.setDiod(0.0, 0.0, 255.0)
    client.gotoXYodom(0, y)
    time.sleep(5)


def AvoidArucoAround(x, y, yaw):
    client.setDiod(0.0, 0.0, 255.0)
    client.setVelXYYaw(x, y, yaw)


def ArucoRegulation(target_id=1):
    client.setDiod(0.0, 255.0, 0.0)
    pid_pitch = PID(1.0, 0.002, 0.2)
    pid_roll = PID(1.0, 0.002, 0.2)
    pid_yaw = PID(0.6, 0.0, 0.5)

    distance = 1.0
    last_height_regulation_time = 0

    while True:
        try:
            errors = client.getArucos()
            print("ARUCO Data:", errors)

            if isinstance(errors, list):
                found_marker = None
                for marker in errors:
                    if isinstance(marker, dict) and marker.get('id') == target_id:
                        found_marker = marker
                        break  

                if found_marker:
                    roll_error = found_marker['pose']['position']['x']
                    pitch_error = found_marker['pose']['position']['z'] - distance
                    height_error = found_marker['pose']['position']['y']
                    yaw_error = found_marker['pose']['orientation']['z']

                    print(f"Дистанция до маркера {target_id}: {found_marker['pose']['position']['z']}")
                    DefaultRegulation(pitch_error, roll_error, pid_pitch, pid_roll, yaw_error, pid_yaw)
                    if abs(height_error) < 0.1 and abs(pitch_error) < 0.15 and abs(roll_error) < 0.15:
                        print(f"Выравнивание по маркеру {target_id} успешно")
                        break
                else:
                    print(f"Маркер {target_id} не виден. Продолжаем поиск...")
        
                    DefaultRegulation(0, 0, pid_pitch, pid_roll, 0, pid_yaw)
            else:
                print("Нет данных от ARUCO-камеры")
                DefaultRegulation(0, 0, pid_pitch, pid_roll, 0, pid_yaw)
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
    print("gotoXYodom?", client.gotoXYodom(1.3, 0), "\n")  # 2.6
    print('Поиск маркера с id 22')
    marker_22 = SearchForArucos(target_id=22)
    if marker_22:
        ArucoRegulation()
        AvoidAruco(0, 1.3)
    

    # пролёт влево
    print('Поиск маркера ID = 16')
    marker_16 = SearchForArucos(target_id=16)
    if marker_16:
        ArucoRegulation(target_id=16)
        AvoidArucoAround(0, 0, math.pi)


    # пролёт вперёд
    print("gotoXYodom?", client.gotoXYodom(1.3, 0), "\n")  # 2.5
    # ищем aruco
    print('Поиск маркера с ID 25')
    marker_25 = ArucoRegulation(target_id=25)
    if marker_25:
        ArucoRegulation(target_id=25)
        AvoidAruco(0, 1)
    
    
    print('Поиск маркера с ID 19')
    marker_19 = SearchForArucos(target_id=19)
    if marker_19:
        ArucoRegulation(target_id=19)
        # разворот
        AvoidArucoAround(0, 0, math.pi)


    # пролёт вперёд
    print("gotoXYodom?", client.gotoXYodom(1, 0), "\n")  # 1.25

    print('Поиск маркера с ID 14')
    marker_14 = SearchForArucos(target_id=14)
    if marker_14:
        ArucoRegulation(target_id=14)
        # посадка
        print("boarding?", client.boarding(), "\n")
    
    
    print("disconnected?", client.disconnect(), "\n")


client = Drone()
main()
