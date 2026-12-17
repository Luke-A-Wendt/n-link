'''
using model_2 but with slack variables in the objective
'''

import math
import casadi

n = 100# samples
numer_of_links = 6

# model parameters -------------------------------------------------------------

m = [1]*(numer_of_links+1)
a = [1]*(numer_of_links+1) 
I = [1]*(numer_of_links+1)

a[0] = 0
I[0] = 0

x_max = 1

# time step constraints --------------------------------------------------------

h_min = 0.01
h_max = 0.1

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

# control slack
s_ddx = []
for k in range(n):
    s_ddx.append(casadi.MX.sym('s_ddx_'+str(k)+''))
s_ddtheta = []
for k in range(n):
    s_ddtheta.append(casadi.MX.sym('s_ddtheta_'+str(k)+''))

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
    x_init+=[0]
    x = casadi.vertcat(x,
            q[0][k]
        )
    x_init+=[0]
    a_sum = 0
    for j in range(numer_of_links):
        j_x=3*j+1
        j_y=3*j+2
        j_theta=3*j+3

        x = casadi.vertcat(x,
                q[j_x][k]
            )
        x_init+=[0]

        a_sum += a[j+1]
        if k < n/2:
            x = casadi.vertcat(x,
                    q[j_y][k]
                )
            x_init+=[-a_sum]
            x = casadi.vertcat(x,
                    q[j_theta][k]
                )
            x_init+=[-math.pi/2.0]
        else:
            x = casadi.vertcat(x,
                    q[j_y][k]
                )
            x_init+=[a_sum]
            x = casadi.vertcat(x,
                    q[j_theta][k]
                )
            x_init+=[math.pi/2.0]

    for j in range(1,numer_of_links+1):
        x = casadi.vertcat(x,
                alpha[j][k],beta[j][k]
            )
        x_init+=[0,0]
    x = casadi.vertcat(x,
        s_ddx[k],s_ddtheta[k]
        )
    x_init+=[1,1]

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

g = casadi.vertcat(g,s_ddx[0],s_ddtheta[0])# TODO: exclude these var
g_lb = casadi.vertcat(g_lb,0,0)
g_ub = casadi.vertcat(g_ub,casadi.inf,casadi.inf)

g = casadi.vertcat(g,s_ddx[-1],s_ddtheta[-1])# TODO: exclude these var
g_lb = casadi.vertcat(g_lb,0,0)
g_ub = casadi.vertcat(g_ub,casadi.inf,casadi.inf)

for k in range(n):

    g = casadi.vertcat(g,q[0][k])
    g_lb = casadi.vertcat(g_lb,-x_max)
    g_ub = casadi.vertcat(g_ub,x_max)

    if k > 0 and k < n-1:
        
        dq = []
        for j in range(3*numer_of_links+1):
            dq.append((q[j][k+1]-q[j][k])/h)

        ddq = []
        for j in range(3*numer_of_links+1):
            ddq.append((q[j][k+1]-2*q[j][k]+q[j][k-1])/pow(h,2))

        g = casadi.vertcat(g,
        s_ddx[k]+ddq[0],
        s_ddx[k]-ddq[0]
        )
        g_lb = casadi.vertcat(g_lb,0,0)
        g_ub = casadi.vertcat(g_ub,casadi.inf,casadi.inf) 

        for j in range(numer_of_links):
            j_theta=3*j+3
            g = casadi.vertcat(g,
            s_ddtheta[k]+ddq[j_theta],
            s_ddtheta[k]-ddq[j_theta]
            )
            g_lb = casadi.vertcat(g_lb,0,0)
            g_ub = casadi.vertcat(g_ub,casadi.inf,casadi.inf)       

        eqs = [
            a[1]*casadi.cos(q[3][k]) + q[0][k] - q[1][k],
            a[2]*casadi.cos(q[6][k]) + q[1][k] - q[4][k],
            a[3]*casadi.cos(q[9][k]) + q[4][k] - q[7][k],
            a[4]*casadi.cos(q[12][k]) - q[10][k] + q[7][k],
            a[5]*casadi.cos(q[15][k]) + q[10][k] - q[13][k],
            a[6]*casadi.cos(q[18][k]) + q[13][k] - q[16][k],
            a[1]*casadi.sin(q[3][k]) - q[2][k],
            a[2]*casadi.sin(q[6][k]) + q[2][k] - q[5][k],
            a[3]*casadi.sin(q[9][k]) + q[5][k] - q[8][k],
            a[4]*casadi.sin(q[12][k]) - q[11][k] + q[8][k],
            a[5]*casadi.sin(q[15][k]) + q[11][k] - q[14][k],
            a[6]*casadi.sin(q[18][k]) + q[14][k] - q[17][k],
            alpha[1][k] - ddq[0]*m[0] + u[k],
            -alpha[1][k] + alpha[2][k] - ddq[1]*m[1],
            -beta[1][k] + beta[2][k] - ddq[2]*m[1] - 9.81*m[1],
            -I[1]*ddq[3] - a[1]*alpha[1][k]*casadi.sin(q[3][k]) + a[1]*beta[1][k]*casadi.cos(q[3][k]),
            -alpha[2][k] + alpha[3][k] - ddq[4]*m[2],
            -beta[2][k] + beta[3][k] - ddq[5]*m[2] - 9.81*m[2],
            -I[2]*ddq[6] - a[2]*alpha[2][k]*casadi.sin(q[6][k]) + a[2]*beta[2][k]*casadi.cos(q[6][k]),
            -alpha[3][k] + alpha[4][k] - ddq[7]*m[3],
            -beta[3][k] + beta[4][k] - ddq[8]*m[3] - 9.81*m[3],
            -I[3]*ddq[9] - a[3]*alpha[3][k]*casadi.sin(q[9][k]) + a[3]*beta[3][k]*casadi.cos(q[9][k]),
            -alpha[4][k] + alpha[5][k] - ddq[10]*m[4],
            -beta[4][k] + beta[5][k] - ddq[11]*m[4] - 9.81*m[4],
            -I[4]*ddq[12] - a[4]*alpha[4][k]*casadi.sin(q[12][k]) + a[4]*beta[4][k]*casadi.cos(q[12][k]),
            -alpha[5][k] + alpha[6][k] - ddq[13]*m[5],
            -beta[5][k] + beta[6][k] - ddq[14]*m[5] - 9.81*m[5],
            -I[5]*ddq[15] - a[5]*alpha[5][k]*casadi.sin(q[15][k]) + a[5]*beta[5][k]*casadi.cos(q[15][k]),
            -alpha[6][k] - ddq[16]*m[6],
            -beta[6][k] - ddq[17]*m[6] - 9.81*m[6],
            -I[6]*ddq[18] - a[6]*alpha[6][k]*casadi.sin(q[18][k]) + a[6]*beta[6][k]*casadi.cos(q[18][k])
        ]

        for eq in eqs:
            g = casadi.vertcat(g,eq)
            g_lb = casadi.vertcat(g_lb,0)
            g_ub = casadi.vertcat(g_ub,0)

# objective function ----------------------------------------------------------

f=0
for k in range(n):
    f+=s_ddx[k]
    f+=s_ddtheta[k]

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

h = d[h]
t_opt = []
u_opt   = []
for k in range(n):
    t_opt.append(k*h)
    u_opt.append(d[u[k]])

x_opt = []
l = []
for k in range(n):
    l.append(d[q[0][k]])
x_opt.append(l)
for j in range(numer_of_links):
    j_x=3*j+1
    l = []
    for k in range(n):
        l.append(d[q[j_x][k]])
    x_opt.append(l)

y_opt = []
l = []
for k in range(n):
    l.append(0)
y_opt.append(l)
for j in range(numer_of_links):
    j_y=3*j+2
    l = []
    for k in range(n):
        l.append(d[q[j_y][k]])
    y_opt.append(l)

theta_opt = []
l = []
for k in range(n):
    l.append(0)
theta_opt.append(l)
for j in range(numer_of_links):
    j_theta=3*j+3
    l = []
    for k in range(n):
        l.append(d[q[j_theta][k]])
    theta_opt.append(l)

print('h = ',h)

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
        l = x_max
        for j in range(len(a)):
            l += a[j]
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