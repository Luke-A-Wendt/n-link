import math
import casadi

n = 50# samples

# model parameters -------------------------------------------------------------

m_0 = 1
m_1 = 1
a_1 = 1
b_1 = 1
I_1 = 1

# time step constraints --------------------------------------------------------

h_min = 0.001
h_max = 0.1

# bounds -----------------------------------------------------------------------

u_max = casadi.inf
du_max = casadi.inf
x_max = 1
dx_max = 1
ddx_max = 1

# variables --------------------------------------------------------------------

q_0     = []
q_1     = []

dq_0     = []
dq_1     = []

u       = []

for k in range(n):# system variables

    q_0.append(casadi.MX.sym('q_0_'+str(k)))
    q_1.append(casadi.MX.sym('q_1_'+str(k)))

    dq_0.append(casadi.MX.sym('dq_0_'+str(k)))
    dq_1.append(casadi.MX.sym('dq_1_'+str(k)))

    # input
    u.append(casadi.MX.sym('u_'+str(k)))

h = casadi.MX.sym('h')

# variable vector --------------------------------------------------------------

x = casadi.vertcat()
x_init = []

for k in range(n):

    x = casadi.vertcat(x,
            q_0[k],q_1[k],
            dq_0[k],dq_1[k],
            u[k])
    x_init+=[0,0,
            0,0,
            0]

x = casadi.vertcat(x,h)
x_init.append(h_min)

# constraint equations ---------------------------------------------------------

g = casadi.vertcat()
g_ub = casadi.vertcat()
g_lb = casadi.vertcat()

# initial state

g = casadi.vertcat(g,
        q_0[0],
        q_1[0]+math.pi/2.0,
        dq_0[0],
        dq_1[0]
        )
g_lb = casadi.vertcat(g_lb,0,0,0,0)
g_ub = casadi.vertcat(g_ub,0,0,0,0)

g = casadi.vertcat(g,
        u[0],
        (u[1]-u[0])/h
        )
g_lb = casadi.vertcat(g_lb,0,0)
g_ub = casadi.vertcat(g_ub,0,0)

for k in range(n):
    g = casadi.vertcat(g,
        u[k]
        )
    g_lb = casadi.vertcat(g_lb,-u_max)
    g_ub = casadi.vertcat(g_ub,u_max)

    if k < n-1:
        g = casadi.vertcat(g,
            (u[k+1]-u[k])/h
            )
        g_lb = casadi.vertcat(g_lb,-du_max)
        g_ub = casadi.vertcat(g_ub,du_max)

    g = casadi.vertcat(g,
        q_0[k]
        )
    g_lb = casadi.vertcat(g_lb,-x_max)
    g_ub = casadi.vertcat(g_ub,x_max)

    g = casadi.vertcat(g,
        dq_0[k]
        )
    g_lb = casadi.vertcat(g_lb,-dx_max)
    g_ub = casadi.vertcat(g_ub,dx_max)

    if  k < n-1:# k, k+1
        g = casadi.vertcat(g,
            dq_0[k]-(q_0[k+1]-q_0[k])/h,
            dq_1[k]-(q_1[k+1]-q_1[k])/h,
            )
        g_lb = casadi.vertcat(g_lb,0,0)
        g_ub = casadi.vertcat(g_ub,0,0)

    # if  k < n-1:# k, k+1
    #     g = casadi.vertcat(g,
    #         (dq_0[k+1]-dq_0[k])/h, (dq_1[k+1]-dq_1[k])/h
    #         )
    #     g_lb = casadi.vertcat(g_lb,-ddx_max,-ddt_max)
    #     g_ub = casadi.vertcat(g_ub,ddx_max,ddt_max)

    if k > 0 and k < n-1:
        g = casadi.vertcat(g,
            -(dq_0[k+1]-dq_0[k])/h*m_0 + m_1*(-(dq_0[k+1]-dq_0[k])/h + (dq_1[k+1]-dq_1[k])/h*b_1*casadi.sin(q_1[k]) + b_1*dq_1[k]**2*casadi.cos(q_1[k])) + u[k],
            (dq_0[k+1]-dq_0[k])/h*b_1*m_1*casadi.sin(q_1[k]) - (dq_1[k+1]-dq_1[k])/h*I_1 - (dq_1[k+1]-dq_1[k])/h*b_1**2*m_1 - 9.81*b_1*m_1*casadi.cos(q_1[k])
            )
        g_lb = casadi.vertcat(g_lb,0,0)
        g_ub = casadi.vertcat(g_ub,0,0)

g = casadi.vertcat(g,
    h
    )
g_lb = casadi.vertcat(g_lb,h_min)
g_ub = casadi.vertcat(g_ub,h_max)

g = casadi.vertcat(g,
    q_0[-1],
    q_1[-1]-math.pi/2.0
    )
g_lb = casadi.vertcat(g_lb,0,0)
g_ub = casadi.vertcat(g_ub,0,0)

g = casadi.vertcat(g,
    dq_0[-1],dq_1[-1] 
    )
g_lb = casadi.vertcat(g_lb,0,0)
g_ub = casadi.vertcat(g_ub,0,0)

# objective function ----------------------------------------------------------

f=h
for k in range(n):
    f+=(q_1[k]-math.pi/2.0)**2
    f+=u[k]**2
    f+=dq_0[k]**2
    f+=dq_1[k]**2
    if k<n-1:
        f+=1000*pow((dq_0[k+1]-dq_0[k])/h,2)
        f+=1000*pow((dq_1[k+1]-dq_1[k])/h,2)
        
        # f+=100*pow((u[k+1]-u[k])/h,2)
        if k > 0:
            f+=100*pow((2*u[k]-u[k-1]-u[k+1])/pow(h,2),2)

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
fig = plt.figure(figsize=(10,90/16.0), dpi=1000)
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
        
        plt.xlim([-x_max-a_1,x_max+a_1])
        plt.ylim([-1.3*a_1,1.3*a_1])
        plt.xticks([-x_max,x_max])
        plt.yticks([-a_1,a_1])
        ax.set(xlabel='x')
        ax.set(ylabel='y')
        writer.grab_frame()
        plt.clf()