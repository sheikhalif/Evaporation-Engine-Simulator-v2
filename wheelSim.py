import math
import os
import matplotlib.pyplot as plt
import random

#Simulation data
ang_pos = 0
ang_vel = 0
ang_acc = 0
tau = 0
t = 0
dt = 0.1
step = 0
run_flag = True

#Design data (EED01.2)
# I_wheel = 0.004912
# clip_mass = 0.003712*6 #d-less
# clip_centroid_moment = 0.00000669*6 #d-less
# initial_d = 0.20566 #meters
# cellophane_length = 0.12933 #meters
# num_clips = 8
# humid_angle_start = math.pi/2
# humid_angle_end = 3*math.pi/2

#Design data (EED04)
I_wheel = 0.00528*2
clip_mass = 0.008744*4 #d-less
clip_centroid_moment = 0.00002135*4 #d-less
initial_d = 0.253 #meters
cellophane_length = 0.137 #meters
num_clips = 8
humid_angle_start = math.pi/2
humid_angle_end = 3*math.pi/2


#Cellophane data
max_strain = 1.02 #2% strain
max_strain_time = 15 #seconds
wet_to_dry_time_ratio = 3

#Bearing friction data
tau_static_base = 0.00010274*5
bearing_kinetic_constant = 0.8
tau_kinetic = bearing_kinetic_constant*tau_static_base
bearing_profile_seed = random.randint(1, 100)

#Mass clip information, [theta, r] (EED01.2)
clip_pos = [[math.pi/8, initial_d], [3*math.pi/8, initial_d], [5*math.pi/8, initial_d], [7*math.pi/8, initial_d], [9*math.pi/8, initial_d], [11*math.pi/8, initial_d], [13*math.pi/8, initial_d], [15*math.pi/8, initial_d]]

#Calculate total moment of inertia
def calcMoments(clip_pos):
    I_total = I_wheel
    for i in range(num_clips):
        I_total += (clip_centroid_moment + clip_mass*(clip_pos[i][1])**2)
    return I_total

#Calculate x center of mass (where gravity acts)
def calc_xCOM (clip_pos):
    x_COM = 0;
    for i in range(num_clips):
        x_COM += clip_pos[i][1]*math.cos(clip_pos[i][0])
    return x_COM/num_clips

#Move clips in humid region
def updateClips (clip_pos):
    for i in range(num_clips):
        if (clip_pos[i][0] >= humid_angle_start and clip_pos[i][0] <= humid_angle_end):
            if (clip_pos[i][1] <= initial_d + (max_strain-1)*cellophane_length):
                clip_pos[i][1] += (max_strain-1)*cellophane_length/max_strain_time*dt
        else:
            if (clip_pos[i][1] > initial_d):
                clip_pos[i][1] -= (max_strain-1)*cellophane_length/max_strain_time/wet_to_dry_time_ratio*dt
            else:
                clip_pos[i][1] = initial_d;
        clip_pos[i][0] += ang_vel*dt
        clip_pos[i][0] = clip_pos[i][0] % (2*math.pi)
    return clip_pos

def printClipPercent (clip_pos):
    percent = [0, 0, 0, 0, 0, 0, 0, 0]
    for i in range (8):
        percent[i] = (clip_pos[i][1] - initial_d) / ((max_strain-1)*cellophane_length) * 100
    print(f"Clips: [{percent[0]:.0f}%, {percent[1]:.0f}%, {percent[2]:.0f}%, {percent[3]:.0f}%, {percent[4]:.0f}%, {percent[5]:.0f}%, {percent[6]:.0f}%, {percent[7]:.0f}%]\n")

def on_key(event):
    global run_flag
    if event.key == 'escape':
        print("ESC pressed — exiting simulation.")
        run_flag = False

plt.ion()  # interactive mode on
fig, ax = plt.subplots()
line, = ax.plot([], [])  # empty line; we'll fill data as we go

ax.set_xlabel("Time (s)")
ax.set_ylabel("Angle (rad)")
ax.set_title("Wheel Angle vs Time")

t_data = []
ang_data = []

fig.canvas.mpl_connect('key_press_event', on_key)

while run_flag:
    plot_every = 1  # update plot every N simulation steps
    random.seed(ang_pos*bearing_profile_seed)
    tau_static = tau_static_base * random.uniform(0.8, 1.2)
    x_COM = calc_xCOM(clip_pos)
    tau = -8*clip_mass*x_COM*9.81
    if (t % 1 <= 0.1):
        print("Instant torque:", tau)
    if abs(ang_vel) <= 0.001:
        if abs(tau) <= tau_static:
            tau = 0
        else:
            tau+= -1*tau_static*math.copysign(1, tau)
    else:
        tau += -bearing_kinetic_constant*tau_static*math.copysign(1, ang_vel)
    if (t % 1 <= 0.1):
        print("\nAcceleration:", ang_acc, "\nVelocity:", ang_vel, "( RPM:", (ang_vel/2/math.pi*60), ")\nPosition:", ang_pos, "\nTorque:", tau, "\nMoments:", calcMoments(clip_pos), "\nTime:", t)
        printClipPercent(clip_pos)
        print("Instant torque:", tau)
    ang_acc = tau/calcMoments(clip_pos)
    ang_vel += ang_acc*dt
    ang_pos += ang_vel*dt
    ang_pos = ang_pos % (2*math.pi)

    t_data.append(t)
    ang_data.append(ang_pos)
    line.set_xdata(t_data)
    line.set_ydata(ang_data)
    ax.relim()
    ax.autoscale_view()

    plt.pause(0.0001)  # brief pause so GUI can update
    t+= dt
    updateClips(clip_pos)
    #plt.ioff()
    plt.show()
