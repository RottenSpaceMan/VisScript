import math
import time
from servo_smoother import ServoSmoother
from servo_controller import ServoController

class InverseKinematics:
    def __init__(self):
        self.l1 = 14
        self.l2 = 17
    
    def get_angles(self,x,y,z):
        r = math.sqrt(x**2 + y**2 + z**2)
        #Check if target is out of reach
        if r > self.l1 + self.l2 or r < abs(self.l1 - self.l2):
            return None

        theta1 = math.atan2(y,x)

        theta3 = math.acos((self.l1**2 + self.l2**2 - (x**2 + y**2 + z**2))/(2*self.l1*self.l2))

        alpha = math.asin(z/r)

        # beta = math.atan2((self.l2 * math.sin(theta3)),(self.l1 + self.l2*math.cos(theta3)))
        beta = math.acos(((self.l1**2 + r**2) - self.l2**2)/(2*self.l1*r))

        theta2 = alpha + beta

        return (math.degrees(theta1),math.degrees(theta2),math.degrees(theta3))

if __name__ == "__main__":
    ik = InverseKinematics()
    servo = ServoController()
    smoother = ServoSmoother(servo)

    while True:
        x = float(input("Enter x: "))
        y = float(input("Enter y: "))
        z = float(input("Enter z: "))
        angles = ik.get_angles(x, y, z)
        new_targets = {}
                    
        if angles:
            theta1, theta2, theta3 = angles
            # Map calculated angles to joints
            # j1 = Shoulder (Theta2)
            # j2 = Elbow (Theta1)
            new_targets['j0'] = theta1
            new_targets['j1'] = theta2
            new_targets['j2'] = 180 - theta3
            print(f"IK: x={x}, y={y}, z={z} -> j0={theta1:.2f}, j1={theta2:.2f}, j2={theta3:.2f}")
            smoother.set_all_targets(new_targets)
            
            # Keep calling update() until all servos reach their targets
            while True:
                smoother.update()
                # Check if all servos have reached their targets
                all_reached = all(
                    abs(smoother.current_angles[i] - smoother.target_angles[i]) < smoother.step_sizes[i]
                    for i in range(smoother.servo_count)
                )
                if all_reached:
                    break
                time.sleep(0.02)  # ~50Hz update rate
            
            print("Movement complete.")
        else:
            print(f"IK: Target ({x}, {y}, {z}) out of reach.")


        

    # def get_angles(self, x, y):
    #     # Distance from origin
    #     h = math.sqrt(x**2 + y**2)
        
    #     # Check if target is out of reach
    #     if h > self.a1 + self.a2:
    #         return None
            
    #     # Calculate theta1 (Elbow)
    #     # Using Law of Cosines
    #     try:
    #         theta1 = math.acos((h**2 - self.a1**2 - self.a2**2) / (-2 * self.a1 * self.a2))
    #     except ValueError:
    #         return None

    #     # Calculate theta2 (Shoulder)
    #     phi1 = math.atan2(y, x)
    #     try:
    #         phi2 = math.acos((self.a2 ** 2 - h ** 2 - self.a1 ** 2) / (-2 * self.a1 * h))
    #     except ValueError:
    #         return None
            
    #     theta2 = phi1 + phi2
        
    #     return math.degrees(theta1), math.degrees(theta2)

