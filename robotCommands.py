from gpiozero import Motor
from time import sleep
from gpiozero.pins.lgpio import LGPIOFactory
from gpiozero import Device

from pathfind import lawOfCosines, lawOfSines
Device.pin_factory = LGPIOFactory()

# PIN = (forward,backward)
BACK_LEFT = Motor(2,3)
CENTER_LEFT = Motor(3,4)
FRONT_LEFT = Motor(5,6)

BACK_RIGHT = Motor(2,3)
CENTER_RIGHT = Motor(3,4)
FRONT_RIGHT = Motor(5,6)

leftMotors = [BACK_LEFT,CENTER_LEFT,FRONT_LEFT]
rightMotors = [BACK_RIGHT,CENTER_RIGHT,FRONT_RIGHT]

TIME_TO_360 = 10 # Seconds

VELOCITY = 6 # In/Sec

def goForward(speed = 1):
    for motor in leftMotors:
        motor.forward(speed)
    for motor in rightMotors:
        motor.forward(speed)
def goLeft(speed = 1):
    for motor in leftMotors:
        motor.backward(speed)
    for motor in rightMotors:
        motor.forward(speed)
def goRight(speed = 1):
    for motor in leftMotors:
        motor.forward(speed)
    for motor in rightMotors:
        motor.backward(speed)

def stopMotors():
    for motor in leftMotors:
        motor.stop()
    for motor in rightMotors:
        motor.stop()
# TODO: Plan to go to part-way defined by pathfind, then goal.
def toCommands(pathPoints):
    commands = []
    for i in range(len(pathPoints)):






def main(speed):
    goForward(speed)
    sleep(5)
    goLeft(speed)
    sleep(5)
    goRight(speed)
    sleep(5)

main(1)
