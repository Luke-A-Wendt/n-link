'''
using model_2
'''

import math
import casadi
from random import random as rand

n = 100# samples
numer_of_links = 2

# model parameters -------------------------------------------------------------

m = [1]*(numer_of_links+1)
a = [1]*(numer_of_links+1) 
I = [1]*(numer_of_links+1)

a[0] = 0
I[0] = 0

x_max = 1

# time step constraints --------------------------------------------------------

h_min = 0.01
h_max = 1.0

# variables --------------------------------------------------------------------


u = []
for k in range(n):
    u.append(casadi.MX.sym('u_'+str(k)+''))

q = []
for j in range(3*numer_of_links+1):
    l = []
    for k in range(n):
        l.append(casadi.MX.sym('q_'+str(j)+'_'+str(k)+''))
    q.append(l)

alpha = []
for j in range(numer_of_links+1):
    l = []
    for k in range(n):
        l.append(casadi.MX.sym('alpha_'+str(j)+'_'+str(k)+''))
    alpha.append(l)

beta = []
for j in range(numer_of_links+1):
    l = []
    for k in range(n):
        l.append(casadi.MX.sym('alpha_'+str(j)+'_'+str(k)+''))
    beta.append(l)

h = casadi.MX.sym('h')

# variable vector --------------------------------------------------------------

x = casadi.vertcat()
x_init = []

x = casadi.vertcat(x,h)
x_init.append(h_min)

for k in range(n):
    x = casadi.vertcat(x,
            u[k]
        )
    x_init+=[rand()]
    for j in range(3*numer_of_links+1):
        x = casadi.vertcat(x,
                q[j][k]
            )
        x_init+=[rand()]
    for j in range(numer_of_links+1):
        x = casadi.vertcat(x,
                alpha[j][k]
            )
        x_init+=[0]
    for j in range(numer_of_links+1):
        x = casadi.vertcat(x,
                beta[j][k]
            )
        x_init+=[0]

# constraint equations ---------------------------------------------------------

g = casadi.vertcat()
g_ub = casadi.vertcat()
g_lb = casadi.vertcat()

# initial state

g = casadi.vertcat(g,
    q[0][0]
    )
g_lb = casadi.vertcat(g_lb,0)
g_ub = casadi.vertcat(g_ub,0)

for j in range(3*numer_of_links+1):
    if j>0 and j%3 == 0:# absolute angles at j = 3,6,9,...
        g = casadi.vertcat(g,
            q[j][0]+math.pi/2.0
            )
        g_lb = casadi.vertcat(g_lb,0)
        g_ub = casadi.vertcat(g_ub,0)

for j in range(3*numer_of_links+1):
    g = casadi.vertcat(g,
        (q[j][1]-q[j][0])/h
        )
    g_lb = casadi.vertcat(g_lb,0)
    g_ub = casadi.vertcat(g_ub,0)

# terminal state

g = casadi.vertcat(g,
    q[0][-1]
    )
g_lb = casadi.vertcat(g_lb,0)
g_ub = casadi.vertcat(g_ub,0)

for j in range(3*numer_of_links+1):
    if j>0 and j%3 == 0:# absolute angles at j = 3,6,9,...
        g = casadi.vertcat(g,
            q[j][-1]-math.pi/2.0
            )
        g_lb = casadi.vertcat(g_lb,0)
        g_ub = casadi.vertcat(g_ub,0)

for j in range(3*numer_of_links+1):
    g = casadi.vertcat(g,
        (q[j][-1]-q[j][-2])/h
        )
    g_lb = casadi.vertcat(g_lb,0)
    g_ub = casadi.vertcat(g_ub,0)

g = casadi.vertcat(g,h)
g_lb = casadi.vertcat(g_lb,h_min)
g_ub = casadi.vertcat(g_ub,h_max)

# constraints at each k

for k in range(n):

    g = casadi.vertcat(g,q[0][k])
    g_lb = casadi.vertcat(g_lb,-x_max)
    g_ub = casadi.vertcat(g_ub,x_max)

    if k > 0 and k < n-1:

        dq = []
        ddq = []
        for j in range(3*numer_of_links+1):
            dq.append((q[j][k+1]-q[j][k])/h)
            ddq.append((q[j][k+1]-2*q[j][k]+q[j][k-1])/pow(h,2))

        eqs = [
            alpha[0][k],
            a[1]*casadi.cos(q[3][k]) + q[0][k] - q[1][k],
            a[2]*casadi.cos(q[6][k]) + q[1][k] - q[4][k],
            alpha[0][k],
            a[1]*casadi.sin(q[3][k]) - q[2][k],
            a[2]*casadi.sin(q[6][k]) + q[2][k] - q[5][k],
            alpha[1][k] - ddq[0]*m[0] + u[k],
            -alpha[1][k] + alpha[2][k] - ddq[1]*m[1],
            -beta[1][k] + beta[2][k] - ddq[2]*m[1] - 9.81*m[1],
            -I[1]*ddq[3] - a[1]*alpha[1][k]*casadi.sin(q[3][k]) + a[1]*beta[1][k]*casadi.cos(q[3][k]),
            -alpha[2][k] - ddq[4]*m[2],
            -beta[2][k] - ddq[5]*m[2] - 9.81*m[2],
            -I[2]*ddq[6] - a[2]*alpha[2][k]*casadi.sin(q[6][k]) + a[2]*beta[2][k]*casadi.cos(q[6][k])
        ]

        for eq in eqs:
            g = casadi.vertcat(g,eq)
            g_lb = casadi.vertcat(g_lb,0)
            g_ub = casadi.vertcat(g_ub,0)

# objective function ----------------------------------------------------------

f=h
for k in range(n):
    f+=pow(q[0][k],2)
    for j in range(3*numer_of_links+1):
        if j>0 and j%3 == 0:# absolute angles at j = 3,6,9,...
            f+=1000*pow(q[j][k]-math.pi/2.0,2)
    f+=1000*u[k]**2
    if k < n-1:
        f += 1000*pow((u[k+1]-u[k])/h,2)
        for j in range(3*numer_of_links+1):
            f+= pow( (q[j][k+1]-q[j][k])/h, 2)
        if k > 0:
            f += pow((u[k+1]-2*u[k]+u[k-1])/pow(h,2),2)
            for j in range(3*numer_of_links+1):
                f+= pow((q[j][k+1]-2*q[j][k]+q[j][k-1])/pow(h,2),2)

# solver -----------------------------------------------------------------------

nlp = {}
nlp['x'] = x# decision vars
nlp['f'] = f# objective
nlp['g'] = g# constraint vector

F = casadi.nlpsol('F','ipopt',nlp)
sol = F(x0=x_init,ubg=g_ub,lbg=g_lb)# TODO: return success falg

# recovering solution ----------------------------------------------------------

sol = sol['x']
d = {}
for k in range(len(x_init)):
    d[x[k]]=float(sol[k])
t_opt = []
u_opt   = []
for k in range(n):
    t_opt.append(k*d[h])
    u_opt.append(d[u[k]])

x_0_opt = []
x_1_opt = []
y_0_opt = []
y_1_opt = []
theta_1_opt = []
for k in range(n):# TODO: clean up variable extraction
    x_0_opt.append(d[q[0][k]])
    x_1_opt.append(d[q[1][k]])
    y_0_opt.append(0)
    y_1_opt.append(d[q[2][k]])
    theta_1_opt.append(d[q[3][k]])

x_opt = []
l = []
for k in range(n):
    l.append(d[q[0][k]])
x_opt.append(l)
for j in range(3*numer_of_links+1):
    j_=3*j+1
    if j_ < 3*numer_of_links+1:
        l = []
        for k in range(n):
            l.append(d[q[j_][k]])
        x_opt.append(l)

y_opt = []
l = []
for k in range(n):
    l.append(0)
y_opt.append(l)
for j in range(3*numer_of_links+1):
    j_=3*j+2
    if j_ < 3*numer_of_links+1:
        l = []
        for k in range(n):
            l.append(d[q[j_][k]])
        y_opt.append(l)

theta_opt = []
l = []
for k in range(n):
    l.append(0)
theta_opt.append(l)
for j in range(3*numer_of_links+1):
    j_=3*j+3
    if j_ < 3*numer_of_links+1:
        l = []
        for k in range(n):
            l.append(d[q[j_][k]])
        theta_opt.append(l)

print('h = ',d[h])

# visualization ----------------------------------------------------------------

import matplotlib.pyplot as plt

fig, ax = plt.subplots(numer_of_links+2, 1,figsize=(10,90/16.0), dpi=200)
ax[0].plot(t_opt,x_opt[0],'.-k')
ax[0].set(ylabel=r'$x$')
ax[0].set_xticks([])
for j in range(1,numer_of_links+1):
    ax[j].plot(t_opt,theta_opt[j],'.-k')
    ax[j].set(ylabel=r'$\theta$_'+str(j))
    ax[j].set_xticks([])
ax[numer_of_links+1].plot(t_opt,u_opt,'.-k')
ax[numer_of_links+1].set(xlabel='t')
ax[numer_of_links+1].set(ylabel=r'$u$')
plt.savefig('sim.png')

# visualization ----------------------------------------------------------------

from matplotlib.patches import Rectangle
import matplotlib.animation as manimation
FFMpegWriter = manimation.writers['ffmpeg']
writer = FFMpegWriter(fps=10)
fig = plt.figure(figsize=(10,10), dpi=100)
with writer.saving(fig, "sim.gif", 100):
    for k in range(n):
        ax = plt.axes()
        ax.set_aspect('equal', adjustable='box')
        x_0,y_0 = (x_opt[0][k],y_opt[0][k])
        x_1,y_1 = (x_opt[1][k],y_opt[1][k])
        for j in range(numer_of_links):        
            plt.plot([x_opt[j][k],x_opt[j+1][k]],[y_opt[j][k],y_opt[j+1][k]],'k')
        plt.plot([-x_max,x_max],[0,0],'k')
        r = 0.1
        plt.plot([-x_max,-x_max],[-r,r],'k')
        plt.plot([x_max,x_max],[-r,r],'k')
        rect = Rectangle((x_opt[0][k]-r,-r),2*r,2*r,facecolor='black')
        ax.add_patch(rect)
        for j in range(1,numer_of_links+1):
            circ = plt.Circle((x_opt[j][k],y_opt[j][k]),r, color='k', fill=True)
            ax.add_patch(circ)        
        l = (x_max+a[1])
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