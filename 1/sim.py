import math
import casadi
n = 100# samples

# model parameters -------------------------------------------------------------
m   = 0.41
l   = 0.22
I   = 0.116
c   = 0.005

# initial conditions -----------------------------------------------------------

x_0         = 0
dx_0        = 0
theta_0     = math.pi
dtheta_0    = 0

# time step constraints --------------------------------------------------------

h_min = 0.001
h_max = 1.0
h_avg = (h_max+h_min)/2.0
h=0.1

# variables --------------------------------------------------------------------

z_1     = []
z_2     = []
z_3     = []
z_4     = []
u       = []

for k in range(n):# system variables

    # state space
    z_1.append(casadi.MX.sym('z_1_'+str(k)))    # x
    z_2.append(casadi.MX.sym('z_2_'+str(k)))    # x'
    z_3.append(casadi.MX.sym('z_3_'+str(k)))    # theta
    z_4.append(casadi.MX.sym('z_4_'+str(k)))    # theta'

    # input
    u.append(casadi.MX.sym('u_'+str(k)))

# h = casadi.MX.sym('h')

# variable vector --------------------------------------------------------------

x = casadi.vertcat()
x_init = []

for k in range(n):

    x = casadi.vertcat(x,z_1[k])
    x_init.append(x_0)

    x = casadi.vertcat(x,z_2[k])
    x_init.append(dx_0)

    x = casadi.vertcat(x,z_3[k])
    x_init.append(theta_0)

    x = casadi.vertcat(x,z_4[k])
    x_init.append(dtheta_0)

    x = casadi.vertcat(x,u[k])
    x_init.append(0)

# x = casadi.vertcat(x,h)
# x_init.append(h_avg)

# constraint equations ---------------------------------------------------------

g = casadi.vertcat()
g_ub = casadi.vertcat()
g_lb = casadi.vertcat()

# initial state

g = casadi.vertcat(g,
        z_1[0]-x_0,
        z_2[0]-dx_0,
        z_3[0]-theta_0,
        z_4[0]-dtheta_0
        )
g_lb = casadi.vertcat(g_lb,0,0,0,0)
g_ub = casadi.vertcat(g_ub,0,0,0,0)

for k in range(n):

    if k < n-1:# k, k+1

        # z' = f(z)
        g = casadi.vertcat(g,

            -(z_1[k+1]-z_1[k])/h
                + z_2[k],

            -(z_2[k+1]-z_2[k])/h
                + u[k],

            -(z_3[k+1]-z_3[k])/h
                + z_4[k],

            -(z_4[k+1]-z_4[k])/h

                +(
                    m*9.81*l*casadi.sin(z_3[k])
                    -c*z_2[k]
                    -m*l*casadi.cos(z_3[k])*u[k]
                )/(I+m*pow(l,2))

            )#  = 0
        g_lb = casadi.vertcat(g_lb,0,0,0,0)
        g_ub = casadi.vertcat(g_ub,0,0,0,0)

    if k < n-1:# k, k+1
        g = casadi.vertcat(g,
            z_1[k],
            z_2[k],
            (z_2[k+1]-z_2[k])/h
            )#  = 0
        g_lb = casadi.vertcat(g_lb,-0.3,-1.3,-22)
        g_ub = casadi.vertcat(g_ub,0.3,1.3,22)

# g = casadi.vertcat(g,
#     h
#     )
# g_lb = casadi.vertcat(g_lb,h_min)
# g_ub = casadi.vertcat(g_ub,h_max)

g = casadi.vertcat(g,
    z_1[-1],z_2[-1],z_3[-1],z_4[-1]
    )
g_lb = casadi.vertcat(g_lb,0,0,0,0)
g_ub = casadi.vertcat(g_ub,0,0,0,0)

# objective function ----------------------------------------------------------

f=0
for k in range(n):
    f+=100000*u[k]**2
    f+=100000*z_1[k]**2
    f+=z_2[k]**2
    f+=100000*z_3[k]**2
    f+=z_4[k]**2
    if k<n-1:
        f+=100*((z_4[k+1]-z_4[k])/h)**2

# solver -----------------------------------------------------------------------

nlp = {}
nlp['x'] = x# decision vars
nlp['f'] = f# objective
nlp['g'] = g# constraint vector

F = casadi.nlpsol('F','ipopt',nlp)
sol = F(x0=x_init,ubg=g_ub,lbg=g_lb)# TODO: return success falg

# recovering solution ----------------------------------------------------------

x_opt = sol['x']
d = {}
for k in range(len(x_init)):
    d[x[k]]=float(x_opt[k])
z_1_opt = []# x
z_2_opt = []# dx
z_3_opt = []# theta
z_4_opt = []# dtheta
u_opt   = []
for k in range(n):
    z_1_opt.append(d[z_1[k]])
    z_2_opt.append(d[z_2[k]])
    z_3_opt.append(d[z_3[k]])
    z_4_opt.append(d[z_4[k]])
    u_opt.append(d[u[k]])

# visualization ----------------------------------------------------------------

import matplotlib.pyplot as plt

fig, ax = plt.subplots(5, 1,figsize=(10,90/16.0), dpi=200)

ax[0].plot(z_1_opt,'.-k')
ax[0].set(ylabel=r'$x$')
ax[0].set_xticks([])

ax[1].plot(z_2_opt,'.-k')
ax[1].set(ylabel=r'$\dot{x}$')
ax[1].set_xticks([])

ax[2].plot(z_3_opt,'.-k')
ax[2].set(ylabel=r'$\theta$')
ax[2].set_xticks([])

ax[3].plot(z_4_opt,'.-k')
ax[3].set(ylabel=r'$\dot{\theta}$')
ax[3].set_xticks([])

ax[4].plot(u_opt,'.-k')
ax[4].set(xlabel='t')
ax[4].set(ylabel=r'$u$')

plt.savefig('sim.png')

# visualization ----------------------------------------------------------------

from matplotlib.patches import Rectangle
import matplotlib.animation as manimation
FFMpegWriter = manimation.writers['ffmpeg']
writer = FFMpegWriter(fps=10)
fig = plt.figure(figsize=(10,90/16.0), dpi=1000)
with writer.saving(fig, "sim.gif", 200):
    for k in range(n):
        ax = plt.axes()
        ax.set_aspect('equal', adjustable='box')
        x,theta = (z_1_opt[k],z_3_opt[k])
        x_1,y_1 = (x,0)
        x_2,y_2 = (x+l*math.cos(math.pi/2.0-theta),l*math.sin(math.pi/2.0-theta))
        plt.plot([x_1,x_2],[y_1,y_2], 'k')
        plt.plot([-0.3,0.3],[0,0],'k')

        plt.plot([-0.3,-0.3],[-0.01,0.01],'k')
        plt.plot([0.3,0.3],[-0.01,0.01],'k')

        r = 0.02
        rect = Rectangle((x-r,-r),2*r,2*r,facecolor='black')
        ax.add_patch(rect)
        circ = plt.Circle((x_2,y_2),r, color='k', fill=True)
        ax.add_patch(circ)
        
        plt.xlim([-0.3-l,0.3+l])
        plt.xticks([-0.3,0.3])
        plt.yticks([-l,l])
        plt.ylim([-1.3*l,1.3*l])
        ax.set(xlabel='x')
        ax.set(ylabel='y')
        writer.grab_frame()
        plt.clf()