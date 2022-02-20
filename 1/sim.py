import math
import casadi
from random import random as rand

n = 100# samples

# model parameters -------------------------------------------------------------

m_0 = 1
m_1 = 1
a_1 = 1
b_1 = a_1
I_1 = m_1*a_1**2

x_max = 1

# time step constraints --------------------------------------------------------

h_min = 0.01
h_max = 1.0

# variables --------------------------------------------------------------------

q_0     = []
q_1     = []
u       = []

for k in range(n):# system variables

    q_0.append(casadi.MX.sym('q_0_'+str(k)))
    q_1.append(casadi.MX.sym('q_1_'+str(k)))
    u.append(casadi.MX.sym('u_'+str(k)))

h = casadi.MX.sym('h')

# variable vector --------------------------------------------------------------

x = casadi.vertcat()
x_init = []

x = casadi.vertcat(x,h)
x_init.append(h_min)

for k in range(n):

    x = casadi.vertcat(x,
            q_0[k],u[k]
        )
    x_init+=[0,0]

    x = casadi.vertcat(x,
            q_1[k]
        )
    if k < n/2:
        x_init+=[-math.pi/2.0]
    else:
        x_init+=[math.pi/2.0]

# constraint equations ---------------------------------------------------------

g = casadi.vertcat()
g_ub = casadi.vertcat()
g_lb = casadi.vertcat()

# terminal states

g = casadi.vertcat(g,
    q_0[0],
    q_1[0]+math.pi/2.0,
    (q_0[1]-q_0[0])/h,
    (q_1[1]-q_1[0])/h
    )
g_lb = casadi.vertcat(g_lb,0,0,0,0)
g_ub = casadi.vertcat(g_ub,0,0,0,0)

g = casadi.vertcat(g,
    q_0[-1],
    q_1[-1]-math.pi/2.0,
    (q_0[-1]-q_0[-2])/h,
    (q_1[-1]-q_1[-2])/h
    )
g_lb = casadi.vertcat(g_lb,0,0,0,0)
g_ub = casadi.vertcat(g_ub,0,0,0,0)

g = casadi.vertcat(g,h)
g_lb = casadi.vertcat(g_lb,h_min)
g_ub = casadi.vertcat(g_ub,h_max)

# constraints at each k

for k in range(n):

    g = casadi.vertcat(g,q_0[k])
    g_lb = casadi.vertcat(g_lb,-x_max)
    g_ub = casadi.vertcat(g_ub,x_max)

    if k > 0 and k < n-1:

        dq_0 = (q_0[k+1]-q_0[k])/h
        dq_1 = (q_1[k+1]-q_1[k])/h

        ddq_0 = (q_0[k+1]-2*q_0[k]+q_0[k-1])/pow(h,2)
        ddq_1 = (q_1[k+1]-2*q_1[k]+q_1[k-1])/pow(h,2)

        r_0 = b_1*ddq_1*m_1*casadi.sin(q_1[k]) + b_1*dq_1**2*m_1*casadi.cos(q_1[k]) - ddq_0*m_0 - ddq_0*m_1 + u[k]

        r_1 = -I_1*ddq_1 - b_1**2*ddq_1*m_1 + b_1*ddq_0*m_1*casadi.sin(q_1[k]) - 9.81*b_1*m_1*casadi.cos(q_1[k])

        g = casadi.vertcat(g,
            r_0,
            r_1
            )
        g_lb = casadi.vertcat(g_lb,0,0)
        g_ub = casadi.vertcat(g_ub,0,0)

# objective function ----------------------------------------------------------

f=h
for k in range(n):
    f+=1000*pow(q_0[k],2)
    f+=1000*(q_1[k]-math.pi/2.0)**2
    f+=u[k]**2
    if k < n-1:
        f+= 10*pow((q_0[k+1]-q_0[k])/h,2)
        f+= 10*pow((q_1[k+1]-q_1[k])/h,2)
        f+= 10*pow((u[k+1]-u[k])/h,2)
        if k > 0:
            f+= 100*pow((q_0[k+1]-2*q_0[k]+q_0[k-1])/pow(h,2),2)
            f+= 100*pow((q_1[k+1]-2*q_1[k]+q_1[k-1])/pow(h,2),2)
            f+= 100*pow((u[k+1]-2*u[k]+u[k-1])/pow(h,2),2)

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
t_opt = []
q_0_opt = []
q_1_opt = []
u_opt   = []
for k in range(n):
    t_opt.append(k*d[h])
    q_0_opt.append(d[q_0[k]])
    q_1_opt.append(d[q_1[k]])
    u_opt.append(d[u[k]])

print('h = ',d[h])

# visualization ----------------------------------------------------------------

import matplotlib.pyplot as plt

fig, ax = plt.subplots(3, 1,figsize=(10,90/16.0), dpi=200)

ax[0].plot(t_opt,q_0_opt,'.-k')
ax[0].set(ylabel=r'$x$')
ax[0].set_xticks([])

ax[1].plot(t_opt,q_1_opt,'.-k')
ax[1].set(ylabel=r'$\theta_1$')
ax[1].set_xticks([])

ax[2].plot(t_opt,u_opt,'.-k')
ax[2].set(xlabel='t')
ax[2].set(ylabel=r'$u$')

plt.savefig('sim.png')

# visualization ----------------------------------------------------------------

from matplotlib.patches import Rectangle
import matplotlib.animation as manimation
FFMpegWriter = manimation.writers['ffmpeg']
writer = FFMpegWriter(fps=10)
fig = plt.figure(figsize=(10,10), dpi=1000)
with writer.saving(fig, "sim.gif", 200):
    for k in range(n):
        ax = plt.axes()
        ax.set_aspect('equal', adjustable='box')
        x,theta = (q_0_opt[k],q_1_opt[k])
        x_0,y_0 = (x,0)
        x_1,y_1 = (x+a_1*math.cos(theta),a_1*math.sin(theta))
        plt.plot([x_0,x_1],[y_0,y_1], 'k')
        plt.plot([-x_max,x_max],[0,0],'k')
        r = 0.1
        plt.plot([-x_max,-x_max],[-r,r],'k')
        plt.plot([x_max,x_max],[-r,r],'k')
        rect = Rectangle((x-r,-r),2*r,2*r,facecolor='black')
        ax.add_patch(rect)
        circ = plt.Circle((x_1,y_1),r, color='k', fill=True)
        ax.add_patch(circ)        
        l = (x_max+a_1)
        plt.xlim([-l,l])
        plt.ylim([-l,l])
        plt.xticks([])
        plt.yticks([])
        ax.spines["top"].set_visible(False)
        ax.spines["bottom"].set_visible(False)
        ax.spines["left"].set_visible(False)
        ax.spines["right"].set_visible(False)
        fig.tight_layout()
        writer.grab_frame()
        plt.clf()