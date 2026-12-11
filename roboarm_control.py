from robstride_dynamics import RobstrideBus, Motor, ParameterType
import time 
import requests


if __name__ == "__main__":
    config = {
        "right_can": "can1",
        "right_motors": {
            "R1": Motor(id=21, model="rs-02"),
            "R2": Motor(id=22, model="rs-00"),
            "R3": Motor(id=23, model="rs-00"),
            "R4": Motor(id=24, model="rs-00"),
            "R5": Motor(id=25, model="rs-05"),
            "R6": Motor(id=26, model="rs-05"),
            "R7": Motor(id=27, model="rs-05"),
            "R8": Motor(id=28, model="rs-05")
        },
        "right_calibration": {
            "R1": { "direction": +1, "homing_offset": 0.0 },
            "R2": { "direction": -1, "homing_offset": 0.0 }
        },

        "left_can": "can0",
        "left_motors": {
            "L1": Motor(id=11, model="rs-02"),
            "L2": Motor(id=12, model="rs-00"),
            "L3": Motor(id=13, model="rs-00"),
            "L4": Motor(id=14, model="rs-00"),
            "L5": Motor(id=15, model="rs-05"),
            "L6": Motor(id=16, model="rs-05"),
            "L7": Motor(id=17, model="rs-05"),
            "L8": Motor(id=18, model="rs-05")
        },
        "left_calibration": {
            "L1": { "direction": -1, "homing_offset": 0.0 },
            "L2": { "direction": -1, "homing_offset": 0.0 }
        },
    }

    R_bus = RobstrideBus(
        channel=config["right_can"], 
        bitrate=1_000_000,
        motors=config["right_motors"],
        # calibration=config["right_calibration"]
    )
    R_bus.connect()

    L_bus = RobstrideBus(
        channel=config["left_can"], 
        bitrate=1_000_000,
        motors=config["left_motors"],
        # calibration=config["left_calibration"]
    )
    L_bus.connect()

    print("Using PP mode.")
    for k, v in config["right_motors"].items():
        print(k)
        R_bus.disable(k)
        R_bus.write(k, ParameterType.MODE, 1)
        R_bus.write(k, ParameterType.PP_VELOCITY_MAX, 0.1)
        R_bus.enable(k)
    for k, v in config["left_motors"].items():
        print(k)
        L_bus.disable(k)
        L_bus.write(k, ParameterType.MODE, 1)
        L_bus.write(k, ParameterType.PP_VELOCITY_MAX, 0.1)
        L_bus.enable(k)
    try:
        hz = 2
        #              *                                  *
        R_q = [-0.70, +0.26, +0.00, -1.66, -0.00, +0.26, +0.00]
        L_q = [+0.70, -0.26, +0.00, +1.66, +0.00, -0.26, +0.00]
        q0 = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]

        t = time.time()
        while True:
            t1 = time.time()

            res = requests.get(url="http://127.0.0.1:5000/api/state")
            data = res.json()
            
            new_R_q = data["right_rad"]
            print("R:", new_R_q)
            new_R_q[1] *= -1
            new_R_q[6] *= -1
            R_q = new_R_q

            new_L_q = data["left_rad"]
            print("L:", new_L_q)
            new_L_q[0] *= -1
            new_L_q[1] *= -1
            new_L_q[3] *= -1
            new_L_q[5] *= -1
            new_L_q[6] *= -1
            L_q = new_L_q

            # if time.time() - t > 40:
            #     R_q = q0 
            #     L_q = q0

            i = 0
            for k in ["R1", "R2", "R3", "R4", "R5", "R6", "R7"]:
                R_bus.write(k, ParameterType.POSITION_TARGET, R_q[i])
                i += 1
            for k, v in config["right_motors"].items():
                pos = R_bus.read(k, ParameterType.MECHANICAL_POSITION)
                vel = R_bus.read(k, ParameterType.MECHANICAL_VELOCITY)
                offset = R_bus.read(k, ParameterType.MECHANICAL_OFFSET)
                print(k, "%+.4f \t %+.4f, \t%+.4f" % (pos, vel, offset))
            print()

            i = 0
            for k in ["L1", "L2", "L3", "L4", "L5", "L6", "L7"]:
                L_bus.write(k, ParameterType.POSITION_TARGET, L_q[i])
                i += 1
            for k, v in config["left_motors"].items():
                pos = L_bus.read(k, ParameterType.MECHANICAL_POSITION)
                vel = L_bus.read(k, ParameterType.MECHANICAL_VELOCITY)
                offset = L_bus.read(k, ParameterType.MECHANICAL_OFFSET)
                print(k, "%+.4f \t %+.4f, \t%+.4f" % (pos, vel, offset))
            print()

            time.sleep(max(0.0, 1.0 / hz - (time.time() - t1)))
    finally:
        for k, v in config["right_motors"].items():
            R_bus.disable(k)
        R_bus.disconnect(disable_torque=False)
        for k, v in config["left_motors"].items():
            L_bus.disable(k)
        L_bus.disconnect(disable_torque=False)
