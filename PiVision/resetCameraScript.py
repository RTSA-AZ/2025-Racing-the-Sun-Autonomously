import subprocess
from gpiozero import LED, Button
from time import sleep

cmd = "sudo systemctl restart camrecord.service"
startCam = "python3 /home/rtsa/Desktop/RTSA/livecam.py"
resetButton = Button(23)
rled = LED(27)
outputButton = False

def blinking():
    for i in range(3):
        rled.on()
        sleep(0.1)
        rled.off()
        sleep(0.2)

while True:
    #outputButton = False
    if resetButton.is_pressed:
        #sleep(10)
        print("running sub process")
        #outputButton = True
        #sleep(5) # for graceful exit
        rled.on()
        subprocess.run(["sudo", "systemctl", "restart", "camrecord.service"])
        #subprocess.run(["python", "/home/rtsa/Desktop/RTSA/camWithButton.py"])
        print("subprocess completed")
        blinking()