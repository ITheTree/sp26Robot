import serial
from calcLidarData import CalcLidarData
import math

def scan():
    com_port = "COM5"

    ser = serial.Serial(port=com_port,
                        baudrate=230400,
                        timeout=5.0,
                        bytesize=8,
                        parity='N',
                        stopbits=1)

    tmpString = ""
    lines = list()
    angles = list()
    distances = list()

    i = 0
    while True:
        loopFlag = True
        flag2c = False

        if (i % 40 == 39):
            angles.clear()
            distances.clear()

            i = 0

        while loopFlag:
            b = ser.read()
            tmpInt = int.from_bytes(b, 'big')

            # 0x54, indicating the beginning of the data packet (LD19 document)
            if (tmpInt == 0x54):
                tmpString += b.hex() + " "
                flag2c = True
                continue

            # 0x2c: fixed value of VerLen (LD19 document)
            elif (tmpInt == 0x2c and flag2c):
                tmpString += b.hex()


                if (not len(tmpString[0:-5].replace(' ','')) == 90):
                    tmpString = ""
                    loopFlag = False
                    flag2c = False
                    continue

                lidarData = CalcLidarData(tmpString[0:-5])
                angles.extend(lidarData.Angle_i)
                distances.extend(lidarData.Distance_i)

                tmpString = ""
                loopFlag = False
            else:
                tmpString += b.hex()+ " "

            x = pathfind(angles,distances)
            flag2c = False
            i += 1
            loopFlag = False

    ser.close()
