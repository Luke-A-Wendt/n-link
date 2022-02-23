import math
import casadi
from casadi import cos
from casadi import sin

n = 100# samples

# model parameters -------------------------------------------------------------

m_0 = 1
m_1 = 1
m_2 = 1
m_3 = 1
m_4 = 1
m_5 = 1

a_1 = 1
a_2 = 1
a_3 = 1
a_4 = 1
a_5 = 1

b_1 = a_1
b_2 = a_2
b_3 = a_3
b_4 = a_4
b_5 = a_5

I_1 = m_1*a_1**2
I_2 = m_2*a_2**2
I_3 = m_3*a_3**2
I_4 = m_4*a_4**2
I_5 = m_5*a_5**2

x_max = 1

# time step constraints --------------------------------------------------------

h_min = 0.01
h_max = 0.1

# variables --------------------------------------------------------------------

q_0 = []
q_1 = []
q_2 = []
q_3 = []
q_4 = []
q_5 = []
u   = []

for k in range(n):# system variables

    q_0.append(casadi.MX.sym('q_0_'+str(k)))
    q_1.append(casadi.MX.sym('q_1_'+str(k)))
    q_2.append(casadi.MX.sym('q_2_'+str(k)))
    q_3.append(casadi.MX.sym('q_3_'+str(k)))
    q_4.append(casadi.MX.sym('q_4_'+str(k)))
    q_5.append(casadi.MX.sym('q_5_'+str(k)))
    u.append(casadi.MX.sym('u_'+str(k)))

h = casadi.MX.sym('h')

# variable vector --------------------------------------------------------------

x = casadi.vertcat()
x_init = []

x = casadi.vertcat(x,h)
x_init.append(h_min)

for k in range(n):

    x = casadi.vertcat(x,
            q_0[k],u[k],q_2[k],q_3[k],q_4[k],q_5[k]
        )
    x_init+=[0,0,0,0,0,0]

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
    q_2[0],
    q_3[0],
    q_4[0],
    q_5[0]
    )
g_lb = casadi.vertcat(g_lb,0,0,0,0,0,0)
g_ub = casadi.vertcat(g_ub,0,0,0,0,0,0)

g = casadi.vertcat(g,
    (q_0[1]-q_0[0])/h,
    (q_1[1]-q_1[0])/h,
    (q_2[1]-q_2[0])/h,
    (q_3[1]-q_3[0])/h,
    (q_4[1]-q_4[0])/h,
    (q_5[1]-q_5[0])/h
    )
g_lb = casadi.vertcat(g_lb,0,0,0,0,0,0)
g_ub = casadi.vertcat(g_ub,0,0,0,0,0,0)

g = casadi.vertcat(g,
    q_0[-1],
    q_1[-1]-math.pi/2.0,
    q_2[-1],
    q_3[-1],
    q_4[-1],
    q_5[-1]
    )
g_lb = casadi.vertcat(g_lb,0,0,0,0,0,0)
g_ub = casadi.vertcat(g_ub,0,0,0,0,0,0)

g = casadi.vertcat(g,
    (q_0[-1]-q_0[-2])/h,
    (q_1[-1]-q_1[-2])/h,
    (q_2[-1]-q_2[-2])/h,
    (q_3[-1]-q_3[-2])/h,
    (q_4[-1]-q_4[-2])/h,
    (q_5[-1]-q_5[-2])/h
    )
g_lb = casadi.vertcat(g_lb,0,0,0,0,0,0)
g_ub = casadi.vertcat(g_ub,0,0,0,0,0,0)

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
        dq_2 = (q_2[k+1]-q_2[k])/h
        dq_3 = (q_3[k+1]-q_3[k])/h
        dq_4 = (q_4[k+1]-q_4[k])/h
        dq_5 = (q_5[k+1]-q_5[k])/h

        ddq_0 = (q_0[k+1]-2*q_0[k]+q_0[k-1])/pow(h,2)
        ddq_1 = (q_1[k+1]-2*q_1[k]+q_1[k-1])/pow(h,2)
        ddq_2 = (q_2[k+1]-2*q_2[k]+q_2[k-1])/pow(h,2)
        ddq_3 = (q_3[k+1]-2*q_3[k]+q_3[k-1])/pow(h,2)
        ddq_4 = (q_4[k+1]-2*q_4[k]+q_4[k-1])/pow(h,2)
        ddq_5 = (q_5[k+1]-2*q_5[k]+q_5[k-1])/pow(h,2)

        r_0 = -ddq_0*m_0 - 0.5*m_1*(-2*b_1*ddq_1*sin(q_1[k]) - 2*b_1*dq_1**2*cos(q_1[k]) + 2*ddq_0) - 0.5*m_2*(-2*a_1*ddq_1*sin(q_1[k]) - 2*a_1*dq_1**2*cos(q_1[k]) - 2*b_2*(ddq_1 + ddq_2)*sin(q_1[k] + q_2[k]) - 2*b_2*(dq_1 + dq_2)**2*cos(q_1[k] + q_2[k]) + 2*ddq_0) - 0.5*m_3*(-2*a_1*(ddq_1 + ddq_2)*sin(q_1[k] + q_2[k]) - 2*a_1*(dq_1 + dq_2)**2*cos(q_1[k] + q_2[k]) - 2*a_2*(ddq_1 + ddq_2)*sin(q_1[k] + q_2[k]) - 2*a_2*(dq_1 + dq_2)**2*cos(q_1[k] + q_2[k]) - 2*b_3*(ddq_1 + ddq_2 + ddq_3)*sin(q_1[k] + q_2[k] + q_3[k]) - 2*b_3*(dq_1 + dq_2 + dq_3)**2*cos(q_1[k] + q_2[k] + q_3[k]) + 2*ddq_0) - 0.5*m_4*(-2*a_1*(ddq_1 + ddq_2 + ddq_3)*sin(q_1[k] + q_2[k] + q_3[k]) - 2*a_1*(dq_1 + dq_2 + dq_3)**2*cos(q_1[k] + q_2[k] + q_3[k]) - 2*a_2*(ddq_1 + ddq_2 + ddq_3)*sin(q_1[k] + q_2[k] + q_3[k]) - 2*a_2*(dq_1 + dq_2 + dq_3)**2*cos(q_1[k] + q_2[k] + q_3[k]) - 2*a_3*(ddq_1 + ddq_2 + ddq_3)*sin(q_1[k] + q_2[k] + q_3[k]) - 2*a_3*(dq_1 + dq_2 + dq_3)**2*cos(q_1[k] + q_2[k] + q_3[k]) - 2*b_4*(ddq_1 + ddq_2 + ddq_3 + ddq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - 2*b_4*(dq_1 + dq_2 + dq_3 + dq_4)**2*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + 2*ddq_0) - 0.5*m_5*(-2*a_1*(ddq_1 + ddq_2 + ddq_3 + ddq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - 2*a_1*(dq_1 + dq_2 + dq_3 + dq_4)**2*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - 2*a_2*(ddq_1 + ddq_2 + ddq_3 + ddq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - 2*a_2*(dq_1 + dq_2 + dq_3 + dq_4)**2*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - 2*a_3*(ddq_1 + ddq_2 + ddq_3 + ddq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - 2*a_3*(dq_1 + dq_2 + dq_3 + dq_4)**2*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - 2*a_4*(ddq_1 + ddq_2 + ddq_3 + ddq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - 2*a_4*(dq_1 + dq_2 + dq_3 + dq_4)**2*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - 2*b_5*(ddq_1 + ddq_2 + ddq_3 + ddq_4 + ddq_5)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k] + q_5[k]) - 2*b_5*(dq_1 + dq_2 + dq_3 + dq_4 + dq_5)**2*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k] + q_5[k]) + 2*ddq_0) + u[k]
        r_1 = -I_1*ddq_1 - 0.5*I_2*(2*ddq_1 + 2*ddq_2) - 0.5*I_3*(2*ddq_1 + 2*ddq_2 + 2*ddq_3) - 0.5*I_4*(2*ddq_1 + 2*ddq_2 + 2*ddq_3 + 2*ddq_4) - 0.5*I_5*(2*ddq_1 + 2*ddq_2 + 2*ddq_3 + 2*ddq_4 + 2*ddq_5) - 9.81*b_1*m_1*cos(q_1[k]) + 0.5*m_1*(-2*b_1**2*dq_1**2*sin(q_1[k])*cos(q_1[k]) - 2*b_1*dq_1*(-b_1*dq_1*sin(q_1[k]) + dq_0)*cos(q_1[k])) - 0.5*m_1*(2*b_1**2*ddq_1*cos(q_1[k])**2 - 4*b_1**2*dq_1**2*sin(q_1[k])*cos(q_1[k]) - 2*b_1*dq_1*(-b_1*dq_1*sin(q_1[k]) + dq_0)*cos(q_1[k]) - 2*b_1*(-b_1*ddq_1*sin(q_1[k]) - b_1*dq_1**2*cos(q_1[k]) + ddq_0)*sin(q_1[k])) - 9.81*m_2*(a_1*cos(q_1[k]) + b_2*cos(q_1[k] + q_2[k])) + 0.5*m_2*((-2*a_1*dq_1*sin(q_1[k]) - 2*b_2*(dq_1 + dq_2)*sin(q_1[k] + q_2[k]))*(a_1*dq_1*cos(q_1[k]) + b_2*(dq_1 + dq_2)*cos(q_1[k] + q_2[k])) + (-2*a_1*dq_1*cos(q_1[k]) - 2*b_2*(dq_1 + dq_2)*cos(q_1[k] + q_2[k]))*(-a_1*dq_1*sin(q_1[k]) - b_2*(dq_1 + dq_2)*sin(q_1[k] + q_2[k]) + dq_0)) - 0.5*m_2*((-2*a_1*sin(q_1[k]) - 2*b_2*sin(q_1[k] + q_2[k]))*(-a_1*ddq_1*sin(q_1[k]) - a_1*dq_1**2*cos(q_1[k]) - b_2*(ddq_1 + ddq_2)*sin(q_1[k] + q_2[k]) - b_2*(dq_1 + dq_2)**2*cos(q_1[k] + q_2[k]) + ddq_0) + (2*a_1*cos(q_1[k]) + 2*b_2*cos(q_1[k] + q_2[k]))*(a_1*ddq_1*cos(q_1[k]) - a_1*dq_1**2*sin(q_1[k]) + b_2*(ddq_1 + ddq_2)*cos(q_1[k] + q_2[k]) - b_2*(dq_1 + dq_2)**2*sin(q_1[k] + q_2[k])) + (-2*a_1*dq_1*sin(q_1[k]) - 2*b_2*(dq_1 + dq_2)*sin(q_1[k] + q_2[k]))*(a_1*dq_1*cos(q_1[k]) + b_2*(dq_1 + dq_2)*cos(q_1[k] + q_2[k])) + (-2*a_1*dq_1*cos(q_1[k]) - 2*b_2*(dq_1 + dq_2)*cos(q_1[k] + q_2[k]))*(-a_1*dq_1*sin(q_1[k]) - b_2*(dq_1 + dq_2)*sin(q_1[k] + q_2[k]) + dq_0)) + 0.5*m_3*((-2*a_1*(dq_1 + dq_2)*sin(q_1[k] + q_2[k]) - 2*a_2*(dq_1 + dq_2)*sin(q_1[k] + q_2[k]) - 2*b_3*(dq_1 + dq_2 + dq_3)*sin(q_1[k] + q_2[k] + q_3[k]))*(a_1*(dq_1 + dq_2)*cos(q_1[k] + q_2[k]) + a_2*(dq_1 + dq_2)*cos(q_1[k] + q_2[k]) + b_3*(dq_1 + dq_2 + dq_3)*cos(q_1[k] + q_2[k] + q_3[k])) + (-2*a_1*(dq_1 + dq_2)*cos(q_1[k] + q_2[k]) - 2*a_2*(dq_1 + dq_2)*cos(q_1[k] + q_2[k]) - 2*b_3*(dq_1 + dq_2 + dq_3)*cos(q_1[k] + q_2[k] + q_3[k]))*(-a_1*(dq_1 + dq_2)*sin(q_1[k] + q_2[k]) - a_2*(dq_1 + dq_2)*sin(q_1[k] + q_2[k]) - b_3*(dq_1 + dq_2 + dq_3)*sin(q_1[k] + q_2[k] + q_3[k]) + dq_0)) - 9.81*m_3*(a_1*cos(q_1[k] + q_2[k]) + a_2*cos(q_1[k] + q_2[k]) + b_3*cos(q_1[k] + q_2[k] + q_3[k])) - 0.5*m_3*((-2*a_1*sin(q_1[k] + q_2[k]) - 2*a_2*sin(q_1[k] + q_2[k]) - 2*b_3*sin(q_1[k] + q_2[k] + q_3[k]))*(-a_1*(ddq_1 + ddq_2)*sin(q_1[k] + q_2[k]) - a_1*(dq_1 + dq_2)**2*cos(q_1[k] + q_2[k]) - a_2*(ddq_1 + ddq_2)*sin(q_1[k] + q_2[k]) - a_2*(dq_1 + dq_2)**2*cos(q_1[k] + q_2[k]) - b_3*(ddq_1 + ddq_2 + ddq_3)*sin(q_1[k] + q_2[k] + q_3[k]) - b_3*(dq_1 + dq_2 + dq_3)**2*cos(q_1[k] + q_2[k] + q_3[k]) + ddq_0) + (2*a_1*cos(q_1[k] + q_2[k]) + 2*a_2*cos(q_1[k] + q_2[k]) + 2*b_3*cos(q_1[k] + q_2[k] + q_3[k]))*(a_1*(ddq_1 + ddq_2)*cos(q_1[k] + q_2[k]) - a_1*(dq_1 + dq_2)**2*sin(q_1[k] + q_2[k]) + a_2*(ddq_1 + ddq_2)*cos(q_1[k] + q_2[k]) - a_2*(dq_1 + dq_2)**2*sin(q_1[k] + q_2[k]) + b_3*(ddq_1 + ddq_2 + ddq_3)*cos(q_1[k] + q_2[k] + q_3[k]) - b_3*(dq_1 + dq_2 + dq_3)**2*sin(q_1[k] + q_2[k] + q_3[k])) + (-2*a_1*(dq_1 + dq_2)*sin(q_1[k] + q_2[k]) - 2*a_2*(dq_1 + dq_2)*sin(q_1[k] + q_2[k]) - 2*b_3*(dq_1 + dq_2 + dq_3)*sin(q_1[k] + q_2[k] + q_3[k]))*(a_1*(dq_1 + dq_2)*cos(q_1[k] + q_2[k]) + a_2*(dq_1 + dq_2)*cos(q_1[k] + q_2[k]) + b_3*(dq_1 + dq_2 + dq_3)*cos(q_1[k] + q_2[k] + q_3[k])) + (-2*a_1*(dq_1 + dq_2)*cos(q_1[k] + q_2[k]) - 2*a_2*(dq_1 + dq_2)*cos(q_1[k] + q_2[k]) - 2*b_3*(dq_1 + dq_2 + dq_3)*cos(q_1[k] + q_2[k] + q_3[k]))*(-a_1*(dq_1 + dq_2)*sin(q_1[k] + q_2[k]) - a_2*(dq_1 + dq_2)*sin(q_1[k] + q_2[k]) - b_3*(dq_1 + dq_2 + dq_3)*sin(q_1[k] + q_2[k] + q_3[k]) + dq_0)) + 0.5*m_4*((-2*a_1*(dq_1 + dq_2 + dq_3)*sin(q_1[k] + q_2[k] + q_3[k]) - 2*a_2*(dq_1 + dq_2 + dq_3)*sin(q_1[k] + q_2[k] + q_3[k]) - 2*a_3*(dq_1 + dq_2 + dq_3)*sin(q_1[k] + q_2[k] + q_3[k]) - 2*b_4*(dq_1 + dq_2 + dq_3 + dq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]))*(a_1*(dq_1 + dq_2 + dq_3)*cos(q_1[k] + q_2[k] + q_3[k]) + a_2*(dq_1 + dq_2 + dq_3)*cos(q_1[k] + q_2[k] + q_3[k]) + a_3*(dq_1 + dq_2 + dq_3)*cos(q_1[k] + q_2[k] + q_3[k]) + b_4*(dq_1 + dq_2 + dq_3 + dq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k])) + (-2*a_1*(dq_1 + dq_2 + dq_3)*cos(q_1[k] + q_2[k] + q_3[k]) - 2*a_2*(dq_1 + dq_2 + dq_3)*cos(q_1[k] + q_2[k] + q_3[k]) - 2*a_3*(dq_1 + dq_2 + dq_3)*cos(q_1[k] + q_2[k] + q_3[k]) - 2*b_4*(dq_1 + dq_2 + dq_3 + dq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]))*(-a_1*(dq_1 + dq_2 + dq_3)*sin(q_1[k] + q_2[k] + q_3[k]) - a_2*(dq_1 + dq_2 + dq_3)*sin(q_1[k] + q_2[k] + q_3[k]) - a_3*(dq_1 + dq_2 + dq_3)*sin(q_1[k] + q_2[k] + q_3[k]) - b_4*(dq_1 + dq_2 + dq_3 + dq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + dq_0)) - 9.81*m_4*(a_1*cos(q_1[k] + q_2[k] + q_3[k]) + a_2*cos(q_1[k] + q_2[k] + q_3[k]) + a_3*cos(q_1[k] + q_2[k] + q_3[k]) + b_4*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k])) - 0.5*m_4*((-2*a_1*sin(q_1[k] + q_2[k] + q_3[k]) - 2*a_2*sin(q_1[k] + q_2[k] + q_3[k]) - 2*a_3*sin(q_1[k] + q_2[k] + q_3[k]) - 2*b_4*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]))*(-a_1*(ddq_1 + ddq_2 + ddq_3)*sin(q_1[k] + q_2[k] + q_3[k]) - a_1*(dq_1 + dq_2 + dq_3)**2*cos(q_1[k] + q_2[k] + q_3[k]) - a_2*(ddq_1 + ddq_2 + ddq_3)*sin(q_1[k] + q_2[k] + q_3[k]) - a_2*(dq_1 + dq_2 + dq_3)**2*cos(q_1[k] + q_2[k] + q_3[k]) - a_3*(ddq_1 + ddq_2 + ddq_3)*sin(q_1[k] + q_2[k] + q_3[k]) - a_3*(dq_1 + dq_2 + dq_3)**2*cos(q_1[k] + q_2[k] + q_3[k]) - b_4*(ddq_1 + ddq_2 + ddq_3 + ddq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - b_4*(dq_1 + dq_2 + dq_3 + dq_4)**2*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + ddq_0) + (2*a_1*cos(q_1[k] + q_2[k] + q_3[k]) + 2*a_2*cos(q_1[k] + q_2[k] + q_3[k]) + 2*a_3*cos(q_1[k] + q_2[k] + q_3[k]) + 2*b_4*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]))*(a_1*(ddq_1 + ddq_2 + ddq_3)*cos(q_1[k] + q_2[k] + q_3[k]) - a_1*(dq_1 + dq_2 + dq_3)**2*sin(q_1[k] + q_2[k] + q_3[k]) + a_2*(ddq_1 + ddq_2 + ddq_3)*cos(q_1[k] + q_2[k] + q_3[k]) - a_2*(dq_1 + dq_2 + dq_3)**2*sin(q_1[k] + q_2[k] + q_3[k]) + a_3*(ddq_1 + ddq_2 + ddq_3)*cos(q_1[k] + q_2[k] + q_3[k]) - a_3*(dq_1 + dq_2 + dq_3)**2*sin(q_1[k] + q_2[k] + q_3[k]) + b_4*(ddq_1 + ddq_2 + ddq_3 + ddq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - b_4*(dq_1 + dq_2 + dq_3 + dq_4)**2*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k])) + (-2*a_1*(dq_1 + dq_2 + dq_3)*sin(q_1[k] + q_2[k] + q_3[k]) - 2*a_2*(dq_1 + dq_2 + dq_3)*sin(q_1[k] + q_2[k] + q_3[k]) - 2*a_3*(dq_1 + dq_2 + dq_3)*sin(q_1[k] + q_2[k] + q_3[k]) - 2*b_4*(dq_1 + dq_2 + dq_3 + dq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]))*(a_1*(dq_1 + dq_2 + dq_3)*cos(q_1[k] + q_2[k] + q_3[k]) + a_2*(dq_1 + dq_2 + dq_3)*cos(q_1[k] + q_2[k] + q_3[k]) + a_3*(dq_1 + dq_2 + dq_3)*cos(q_1[k] + q_2[k] + q_3[k]) + b_4*(dq_1 + dq_2 + dq_3 + dq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k])) + (-2*a_1*(dq_1 + dq_2 + dq_3)*cos(q_1[k] + q_2[k] + q_3[k]) - 2*a_2*(dq_1 + dq_2 + dq_3)*cos(q_1[k] + q_2[k] + q_3[k]) - 2*a_3*(dq_1 + dq_2 + dq_3)*cos(q_1[k] + q_2[k] + q_3[k]) - 2*b_4*(dq_1 + dq_2 + dq_3 + dq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]))*(-a_1*(dq_1 + dq_2 + dq_3)*sin(q_1[k] + q_2[k] + q_3[k]) - a_2*(dq_1 + dq_2 + dq_3)*sin(q_1[k] + q_2[k] + q_3[k]) - a_3*(dq_1 + dq_2 + dq_3)*sin(q_1[k] + q_2[k] + q_3[k]) - b_4*(dq_1 + dq_2 + dq_3 + dq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + dq_0)) + 0.5*m_5*((-2*a_1*(dq_1 + dq_2 + dq_3 + dq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - 2*a_2*(dq_1 + dq_2 + dq_3 + dq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - 2*a_3*(dq_1 + dq_2 + dq_3 + dq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - 2*a_4*(dq_1 + dq_2 + dq_3 + dq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - 2*b_5*(dq_1 + dq_2 + dq_3 + dq_4 + dq_5)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k] + q_5[k]))*(a_1*(dq_1 + dq_2 + dq_3 + dq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + a_2*(dq_1 + dq_2 + dq_3 + dq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + a_3*(dq_1 + dq_2 + dq_3 + dq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + a_4*(dq_1 + dq_2 + dq_3 + dq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + b_5*(dq_1 + dq_2 + dq_3 + dq_4 + dq_5)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k] + q_5[k])) + (-2*a_1*(dq_1 + dq_2 + dq_3 + dq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - 2*a_2*(dq_1 + dq_2 + dq_3 + dq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - 2*a_3*(dq_1 + dq_2 + dq_3 + dq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - 2*a_4*(dq_1 + dq_2 + dq_3 + dq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - 2*b_5*(dq_1 + dq_2 + dq_3 + dq_4 + dq_5)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k] + q_5[k]))*(-a_1*(dq_1 + dq_2 + dq_3 + dq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - a_2*(dq_1 + dq_2 + dq_3 + dq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - a_3*(dq_1 + dq_2 + dq_3 + dq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - a_4*(dq_1 + dq_2 + dq_3 + dq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - b_5*(dq_1 + dq_2 + dq_3 + dq_4 + dq_5)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k] + q_5[k]) + dq_0)) - 0.5*m_5*((-2*a_1*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - 2*a_2*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - 2*a_3*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - 2*a_4*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - 2*b_5*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k] + q_5[k]))*(-a_1*(ddq_1 + ddq_2 + ddq_3 + ddq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - a_1*(dq_1 + dq_2 + dq_3 + dq_4)**2*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - a_2*(ddq_1 + ddq_2 + ddq_3 + ddq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - a_2*(dq_1 + dq_2 + dq_3 + dq_4)**2*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - a_3*(ddq_1 + ddq_2 + ddq_3 + ddq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - a_3*(dq_1 + dq_2 + dq_3 + dq_4)**2*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - a_4*(ddq_1 + ddq_2 + ddq_3 + ddq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - a_4*(dq_1 + dq_2 + dq_3 + dq_4)**2*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - b_5*(ddq_1 + ddq_2 + ddq_3 + ddq_4 + ddq_5)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k] + q_5[k]) - b_5*(dq_1 + dq_2 + dq_3 + dq_4 + dq_5)**2*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k] + q_5[k]) + ddq_0) + (2*a_1*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + 2*a_2*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + 2*a_3*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + 2*a_4*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + 2*b_5*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k] + q_5[k]))*(a_1*(ddq_1 + ddq_2 + ddq_3 + ddq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - a_1*(dq_1 + dq_2 + dq_3 + dq_4)**2*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + a_2*(ddq_1 + ddq_2 + ddq_3 + ddq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - a_2*(dq_1 + dq_2 + dq_3 + dq_4)**2*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + a_3*(ddq_1 + ddq_2 + ddq_3 + ddq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - a_3*(dq_1 + dq_2 + dq_3 + dq_4)**2*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + a_4*(ddq_1 + ddq_2 + ddq_3 + ddq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - a_4*(dq_1 + dq_2 + dq_3 + dq_4)**2*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + b_5*(ddq_1 + ddq_2 + ddq_3 + ddq_4 + ddq_5)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k] + q_5[k]) - b_5*(dq_1 + dq_2 + dq_3 + dq_4 + dq_5)**2*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k] + q_5[k])) + (-2*a_1*(dq_1 + dq_2 + dq_3 + dq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - 2*a_2*(dq_1 + dq_2 + dq_3 + dq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - 2*a_3*(dq_1 + dq_2 + dq_3 + dq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - 2*a_4*(dq_1 + dq_2 + dq_3 + dq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - 2*b_5*(dq_1 + dq_2 + dq_3 + dq_4 + dq_5)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k] + q_5[k]))*(a_1*(dq_1 + dq_2 + dq_3 + dq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + a_2*(dq_1 + dq_2 + dq_3 + dq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + a_3*(dq_1 + dq_2 + dq_3 + dq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + a_4*(dq_1 + dq_2 + dq_3 + dq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + b_5*(dq_1 + dq_2 + dq_3 + dq_4 + dq_5)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k] + q_5[k])) + (-2*a_1*(dq_1 + dq_2 + dq_3 + dq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - 2*a_2*(dq_1 + dq_2 + dq_3 + dq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - 2*a_3*(dq_1 + dq_2 + dq_3 + dq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - 2*a_4*(dq_1 + dq_2 + dq_3 + dq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - 2*b_5*(dq_1 + dq_2 + dq_3 + dq_4 + dq_5)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k] + q_5[k]))*(-a_1*(dq_1 + dq_2 + dq_3 + dq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - a_2*(dq_1 + dq_2 + dq_3 + dq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - a_3*(dq_1 + dq_2 + dq_3 + dq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - a_4*(dq_1 + dq_2 + dq_3 + dq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - b_5*(dq_1 + dq_2 + dq_3 + dq_4 + dq_5)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k] + q_5[k]) + dq_0)) - 9.81*m_5*(a_1*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + a_2*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + a_3*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + a_4*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + b_5*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k] + q_5[k]))
        r_2 = -0.5*I_2*(2*ddq_1 + 2*ddq_2) - 0.5*I_3*(2*ddq_1 + 2*ddq_2 + 2*ddq_3) - 0.5*I_4*(2*ddq_1 + 2*ddq_2 + 2*ddq_3 + 2*ddq_4) - 0.5*I_5*(2*ddq_1 + 2*ddq_2 + 2*ddq_3 + 2*ddq_4 + 2*ddq_5) - 9.81*b_2*m_2*cos(q_1[k] + q_2[k]) + 0.5*m_2*(-2*b_2*(dq_1 + dq_2)*(a_1*dq_1*cos(q_1[k]) + b_2*(dq_1 + dq_2)*cos(q_1[k] + q_2[k]))*sin(q_1[k] + q_2[k]) - 2*b_2*(dq_1 + dq_2)*(-a_1*dq_1*sin(q_1[k]) - b_2*(dq_1 + dq_2)*sin(q_1[k] + q_2[k]) + dq_0)*cos(q_1[k] + q_2[k])) - 0.5*m_2*(-2*b_2*(dq_1 + dq_2)*(a_1*dq_1*cos(q_1[k]) + b_2*(dq_1 + dq_2)*cos(q_1[k] + q_2[k]))*sin(q_1[k] + q_2[k]) - 2*b_2*(dq_1 + dq_2)*(-a_1*dq_1*sin(q_1[k]) - b_2*(dq_1 + dq_2)*sin(q_1[k] + q_2[k]) + dq_0)*cos(q_1[k] + q_2[k]) + 2*b_2*(a_1*ddq_1*cos(q_1[k]) - a_1*dq_1**2*sin(q_1[k]) + b_2*(ddq_1 + ddq_2)*cos(q_1[k] + q_2[k]) - b_2*(dq_1 + dq_2)**2*sin(q_1[k] + q_2[k]))*cos(q_1[k] + q_2[k]) - 2*b_2*(-a_1*ddq_1*sin(q_1[k]) - a_1*dq_1**2*cos(q_1[k]) - b_2*(ddq_1 + ddq_2)*sin(q_1[k] + q_2[k]) - b_2*(dq_1 + dq_2)**2*cos(q_1[k] + q_2[k]) + ddq_0)*sin(q_1[k] + q_2[k])) + 0.5*m_3*((-2*a_1*(dq_1 + dq_2)*sin(q_1[k] + q_2[k]) - 2*a_2*(dq_1 + dq_2)*sin(q_1[k] + q_2[k]) - 2*b_3*(dq_1 + dq_2 + dq_3)*sin(q_1[k] + q_2[k] + q_3[k]))*(a_1*(dq_1 + dq_2)*cos(q_1[k] + q_2[k]) + a_2*(dq_1 + dq_2)*cos(q_1[k] + q_2[k]) + b_3*(dq_1 + dq_2 + dq_3)*cos(q_1[k] + q_2[k] + q_3[k])) + (-2*a_1*(dq_1 + dq_2)*cos(q_1[k] + q_2[k]) - 2*a_2*(dq_1 + dq_2)*cos(q_1[k] + q_2[k]) - 2*b_3*(dq_1 + dq_2 + dq_3)*cos(q_1[k] + q_2[k] + q_3[k]))*(-a_1*(dq_1 + dq_2)*sin(q_1[k] + q_2[k]) - a_2*(dq_1 + dq_2)*sin(q_1[k] + q_2[k]) - b_3*(dq_1 + dq_2 + dq_3)*sin(q_1[k] + q_2[k] + q_3[k]) + dq_0)) - 9.81*m_3*(a_1*cos(q_1[k] + q_2[k]) + a_2*cos(q_1[k] + q_2[k]) + b_3*cos(q_1[k] + q_2[k] + q_3[k])) - 0.5*m_3*((-2*a_1*sin(q_1[k] + q_2[k]) - 2*a_2*sin(q_1[k] + q_2[k]) - 2*b_3*sin(q_1[k] + q_2[k] + q_3[k]))*(-a_1*(ddq_1 + ddq_2)*sin(q_1[k] + q_2[k]) - a_1*(dq_1 + dq_2)**2*cos(q_1[k] + q_2[k]) - a_2*(ddq_1 + ddq_2)*sin(q_1[k] + q_2[k]) - a_2*(dq_1 + dq_2)**2*cos(q_1[k] + q_2[k]) - b_3*(ddq_1 + ddq_2 + ddq_3)*sin(q_1[k] + q_2[k] + q_3[k]) - b_3*(dq_1 + dq_2 + dq_3)**2*cos(q_1[k] + q_2[k] + q_3[k]) + ddq_0) + (2*a_1*cos(q_1[k] + q_2[k]) + 2*a_2*cos(q_1[k] + q_2[k]) + 2*b_3*cos(q_1[k] + q_2[k] + q_3[k]))*(a_1*(ddq_1 + ddq_2)*cos(q_1[k] + q_2[k]) - a_1*(dq_1 + dq_2)**2*sin(q_1[k] + q_2[k]) + a_2*(ddq_1 + ddq_2)*cos(q_1[k] + q_2[k]) - a_2*(dq_1 + dq_2)**2*sin(q_1[k] + q_2[k]) + b_3*(ddq_1 + ddq_2 + ddq_3)*cos(q_1[k] + q_2[k] + q_3[k]) - b_3*(dq_1 + dq_2 + dq_3)**2*sin(q_1[k] + q_2[k] + q_3[k])) + (-2*a_1*(dq_1 + dq_2)*sin(q_1[k] + q_2[k]) - 2*a_2*(dq_1 + dq_2)*sin(q_1[k] + q_2[k]) - 2*b_3*(dq_1 + dq_2 + dq_3)*sin(q_1[k] + q_2[k] + q_3[k]))*(a_1*(dq_1 + dq_2)*cos(q_1[k] + q_2[k]) + a_2*(dq_1 + dq_2)*cos(q_1[k] + q_2[k]) + b_3*(dq_1 + dq_2 + dq_3)*cos(q_1[k] + q_2[k] + q_3[k])) + (-2*a_1*(dq_1 + dq_2)*cos(q_1[k] + q_2[k]) - 2*a_2*(dq_1 + dq_2)*cos(q_1[k] + q_2[k]) - 2*b_3*(dq_1 + dq_2 + dq_3)*cos(q_1[k] + q_2[k] + q_3[k]))*(-a_1*(dq_1 + dq_2)*sin(q_1[k] + q_2[k]) - a_2*(dq_1 + dq_2)*sin(q_1[k] + q_2[k]) - b_3*(dq_1 + dq_2 + dq_3)*sin(q_1[k] + q_2[k] + q_3[k]) + dq_0)) + 0.5*m_4*((-2*a_1*(dq_1 + dq_2 + dq_3)*sin(q_1[k] + q_2[k] + q_3[k]) - 2*a_2*(dq_1 + dq_2 + dq_3)*sin(q_1[k] + q_2[k] + q_3[k]) - 2*a_3*(dq_1 + dq_2 + dq_3)*sin(q_1[k] + q_2[k] + q_3[k]) - 2*b_4*(dq_1 + dq_2 + dq_3 + dq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]))*(a_1*(dq_1 + dq_2 + dq_3)*cos(q_1[k] + q_2[k] + q_3[k]) + a_2*(dq_1 + dq_2 + dq_3)*cos(q_1[k] + q_2[k] + q_3[k]) + a_3*(dq_1 + dq_2 + dq_3)*cos(q_1[k] + q_2[k] + q_3[k]) + b_4*(dq_1 + dq_2 + dq_3 + dq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k])) + (-2*a_1*(dq_1 + dq_2 + dq_3)*cos(q_1[k] + q_2[k] + q_3[k]) - 2*a_2*(dq_1 + dq_2 + dq_3)*cos(q_1[k] + q_2[k] + q_3[k]) - 2*a_3*(dq_1 + dq_2 + dq_3)*cos(q_1[k] + q_2[k] + q_3[k]) - 2*b_4*(dq_1 + dq_2 + dq_3 + dq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]))*(-a_1*(dq_1 + dq_2 + dq_3)*sin(q_1[k] + q_2[k] + q_3[k]) - a_2*(dq_1 + dq_2 + dq_3)*sin(q_1[k] + q_2[k] + q_3[k]) - a_3*(dq_1 + dq_2 + dq_3)*sin(q_1[k] + q_2[k] + q_3[k]) - b_4*(dq_1 + dq_2 + dq_3 + dq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + dq_0)) - 9.81*m_4*(a_1*cos(q_1[k] + q_2[k] + q_3[k]) + a_2*cos(q_1[k] + q_2[k] + q_3[k]) + a_3*cos(q_1[k] + q_2[k] + q_3[k]) + b_4*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k])) - 0.5*m_4*((-2*a_1*sin(q_1[k] + q_2[k] + q_3[k]) - 2*a_2*sin(q_1[k] + q_2[k] + q_3[k]) - 2*a_3*sin(q_1[k] + q_2[k] + q_3[k]) - 2*b_4*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]))*(-a_1*(ddq_1 + ddq_2 + ddq_3)*sin(q_1[k] + q_2[k] + q_3[k]) - a_1*(dq_1 + dq_2 + dq_3)**2*cos(q_1[k] + q_2[k] + q_3[k]) - a_2*(ddq_1 + ddq_2 + ddq_3)*sin(q_1[k] + q_2[k] + q_3[k]) - a_2*(dq_1 + dq_2 + dq_3)**2*cos(q_1[k] + q_2[k] + q_3[k]) - a_3*(ddq_1 + ddq_2 + ddq_3)*sin(q_1[k] + q_2[k] + q_3[k]) - a_3*(dq_1 + dq_2 + dq_3)**2*cos(q_1[k] + q_2[k] + q_3[k]) - b_4*(ddq_1 + ddq_2 + ddq_3 + ddq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - b_4*(dq_1 + dq_2 + dq_3 + dq_4)**2*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + ddq_0) + (2*a_1*cos(q_1[k] + q_2[k] + q_3[k]) + 2*a_2*cos(q_1[k] + q_2[k] + q_3[k]) + 2*a_3*cos(q_1[k] + q_2[k] + q_3[k]) + 2*b_4*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]))*(a_1*(ddq_1 + ddq_2 + ddq_3)*cos(q_1[k] + q_2[k] + q_3[k]) - a_1*(dq_1 + dq_2 + dq_3)**2*sin(q_1[k] + q_2[k] + q_3[k]) + a_2*(ddq_1 + ddq_2 + ddq_3)*cos(q_1[k] + q_2[k] + q_3[k]) - a_2*(dq_1 + dq_2 + dq_3)**2*sin(q_1[k] + q_2[k] + q_3[k]) + a_3*(ddq_1 + ddq_2 + ddq_3)*cos(q_1[k] + q_2[k] + q_3[k]) - a_3*(dq_1 + dq_2 + dq_3)**2*sin(q_1[k] + q_2[k] + q_3[k]) + b_4*(ddq_1 + ddq_2 + ddq_3 + ddq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - b_4*(dq_1 + dq_2 + dq_3 + dq_4)**2*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k])) + (-2*a_1*(dq_1 + dq_2 + dq_3)*sin(q_1[k] + q_2[k] + q_3[k]) - 2*a_2*(dq_1 + dq_2 + dq_3)*sin(q_1[k] + q_2[k] + q_3[k]) - 2*a_3*(dq_1 + dq_2 + dq_3)*sin(q_1[k] + q_2[k] + q_3[k]) - 2*b_4*(dq_1 + dq_2 + dq_3 + dq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]))*(a_1*(dq_1 + dq_2 + dq_3)*cos(q_1[k] + q_2[k] + q_3[k]) + a_2*(dq_1 + dq_2 + dq_3)*cos(q_1[k] + q_2[k] + q_3[k]) + a_3*(dq_1 + dq_2 + dq_3)*cos(q_1[k] + q_2[k] + q_3[k]) + b_4*(dq_1 + dq_2 + dq_3 + dq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k])) + (-2*a_1*(dq_1 + dq_2 + dq_3)*cos(q_1[k] + q_2[k] + q_3[k]) - 2*a_2*(dq_1 + dq_2 + dq_3)*cos(q_1[k] + q_2[k] + q_3[k]) - 2*a_3*(dq_1 + dq_2 + dq_3)*cos(q_1[k] + q_2[k] + q_3[k]) - 2*b_4*(dq_1 + dq_2 + dq_3 + dq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]))*(-a_1*(dq_1 + dq_2 + dq_3)*sin(q_1[k] + q_2[k] + q_3[k]) - a_2*(dq_1 + dq_2 + dq_3)*sin(q_1[k] + q_2[k] + q_3[k]) - a_3*(dq_1 + dq_2 + dq_3)*sin(q_1[k] + q_2[k] + q_3[k]) - b_4*(dq_1 + dq_2 + dq_3 + dq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + dq_0)) + 0.5*m_5*((-2*a_1*(dq_1 + dq_2 + dq_3 + dq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - 2*a_2*(dq_1 + dq_2 + dq_3 + dq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - 2*a_3*(dq_1 + dq_2 + dq_3 + dq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - 2*a_4*(dq_1 + dq_2 + dq_3 + dq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - 2*b_5*(dq_1 + dq_2 + dq_3 + dq_4 + dq_5)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k] + q_5[k]))*(a_1*(dq_1 + dq_2 + dq_3 + dq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + a_2*(dq_1 + dq_2 + dq_3 + dq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + a_3*(dq_1 + dq_2 + dq_3 + dq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + a_4*(dq_1 + dq_2 + dq_3 + dq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + b_5*(dq_1 + dq_2 + dq_3 + dq_4 + dq_5)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k] + q_5[k])) + (-2*a_1*(dq_1 + dq_2 + dq_3 + dq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - 2*a_2*(dq_1 + dq_2 + dq_3 + dq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - 2*a_3*(dq_1 + dq_2 + dq_3 + dq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - 2*a_4*(dq_1 + dq_2 + dq_3 + dq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - 2*b_5*(dq_1 + dq_2 + dq_3 + dq_4 + dq_5)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k] + q_5[k]))*(-a_1*(dq_1 + dq_2 + dq_3 + dq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - a_2*(dq_1 + dq_2 + dq_3 + dq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - a_3*(dq_1 + dq_2 + dq_3 + dq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - a_4*(dq_1 + dq_2 + dq_3 + dq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - b_5*(dq_1 + dq_2 + dq_3 + dq_4 + dq_5)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k] + q_5[k]) + dq_0)) - 0.5*m_5*((-2*a_1*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - 2*a_2*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - 2*a_3*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - 2*a_4*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - 2*b_5*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k] + q_5[k]))*(-a_1*(ddq_1 + ddq_2 + ddq_3 + ddq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - a_1*(dq_1 + dq_2 + dq_3 + dq_4)**2*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - a_2*(ddq_1 + ddq_2 + ddq_3 + ddq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - a_2*(dq_1 + dq_2 + dq_3 + dq_4)**2*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - a_3*(ddq_1 + ddq_2 + ddq_3 + ddq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - a_3*(dq_1 + dq_2 + dq_3 + dq_4)**2*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - a_4*(ddq_1 + ddq_2 + ddq_3 + ddq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - a_4*(dq_1 + dq_2 + dq_3 + dq_4)**2*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - b_5*(ddq_1 + ddq_2 + ddq_3 + ddq_4 + ddq_5)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k] + q_5[k]) - b_5*(dq_1 + dq_2 + dq_3 + dq_4 + dq_5)**2*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k] + q_5[k]) + ddq_0) + (2*a_1*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + 2*a_2*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + 2*a_3*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + 2*a_4*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + 2*b_5*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k] + q_5[k]))*(a_1*(ddq_1 + ddq_2 + ddq_3 + ddq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - a_1*(dq_1 + dq_2 + dq_3 + dq_4)**2*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + a_2*(ddq_1 + ddq_2 + ddq_3 + ddq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - a_2*(dq_1 + dq_2 + dq_3 + dq_4)**2*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + a_3*(ddq_1 + ddq_2 + ddq_3 + ddq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - a_3*(dq_1 + dq_2 + dq_3 + dq_4)**2*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + a_4*(ddq_1 + ddq_2 + ddq_3 + ddq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - a_4*(dq_1 + dq_2 + dq_3 + dq_4)**2*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + b_5*(ddq_1 + ddq_2 + ddq_3 + ddq_4 + ddq_5)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k] + q_5[k]) - b_5*(dq_1 + dq_2 + dq_3 + dq_4 + dq_5)**2*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k] + q_5[k])) + (-2*a_1*(dq_1 + dq_2 + dq_3 + dq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - 2*a_2*(dq_1 + dq_2 + dq_3 + dq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - 2*a_3*(dq_1 + dq_2 + dq_3 + dq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - 2*a_4*(dq_1 + dq_2 + dq_3 + dq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - 2*b_5*(dq_1 + dq_2 + dq_3 + dq_4 + dq_5)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k] + q_5[k]))*(a_1*(dq_1 + dq_2 + dq_3 + dq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + a_2*(dq_1 + dq_2 + dq_3 + dq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + a_3*(dq_1 + dq_2 + dq_3 + dq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + a_4*(dq_1 + dq_2 + dq_3 + dq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + b_5*(dq_1 + dq_2 + dq_3 + dq_4 + dq_5)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k] + q_5[k])) + (-2*a_1*(dq_1 + dq_2 + dq_3 + dq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - 2*a_2*(dq_1 + dq_2 + dq_3 + dq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - 2*a_3*(dq_1 + dq_2 + dq_3 + dq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - 2*a_4*(dq_1 + dq_2 + dq_3 + dq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - 2*b_5*(dq_1 + dq_2 + dq_3 + dq_4 + dq_5)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k] + q_5[k]))*(-a_1*(dq_1 + dq_2 + dq_3 + dq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - a_2*(dq_1 + dq_2 + dq_3 + dq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - a_3*(dq_1 + dq_2 + dq_3 + dq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - a_4*(dq_1 + dq_2 + dq_3 + dq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - b_5*(dq_1 + dq_2 + dq_3 + dq_4 + dq_5)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k] + q_5[k]) + dq_0)) - 9.81*m_5*(a_1*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + a_2*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + a_3*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + a_4*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + b_5*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k] + q_5[k]))
        r_3 = -0.5*I_3*(2*ddq_1 + 2*ddq_2 + 2*ddq_3) - 0.5*I_4*(2*ddq_1 + 2*ddq_2 + 2*ddq_3 + 2*ddq_4) - 0.5*I_5*(2*ddq_1 + 2*ddq_2 + 2*ddq_3 + 2*ddq_4 + 2*ddq_5) - 9.81*b_3*m_3*cos(q_1[k] + q_2[k] + q_3[k]) + 0.5*m_3*(-2*b_3*(dq_1 + dq_2 + dq_3)*(a_1*(dq_1 + dq_2)*cos(q_1[k] + q_2[k]) + a_2*(dq_1 + dq_2)*cos(q_1[k] + q_2[k]) + b_3*(dq_1 + dq_2 + dq_3)*cos(q_1[k] + q_2[k] + q_3[k]))*sin(q_1[k] + q_2[k] + q_3[k]) - 2*b_3*(dq_1 + dq_2 + dq_3)*(-a_1*(dq_1 + dq_2)*sin(q_1[k] + q_2[k]) - a_2*(dq_1 + dq_2)*sin(q_1[k] + q_2[k]) - b_3*(dq_1 + dq_2 + dq_3)*sin(q_1[k] + q_2[k] + q_3[k]) + dq_0)*cos(q_1[k] + q_2[k] + q_3[k])) - 0.5*m_3*(-2*b_3*(dq_1 + dq_2 + dq_3)*(a_1*(dq_1 + dq_2)*cos(q_1[k] + q_2[k]) + a_2*(dq_1 + dq_2)*cos(q_1[k] + q_2[k]) + b_3*(dq_1 + dq_2 + dq_3)*cos(q_1[k] + q_2[k] + q_3[k]))*sin(q_1[k] + q_2[k] + q_3[k]) - 2*b_3*(dq_1 + dq_2 + dq_3)*(-a_1*(dq_1 + dq_2)*sin(q_1[k] + q_2[k]) - a_2*(dq_1 + dq_2)*sin(q_1[k] + q_2[k]) - b_3*(dq_1 + dq_2 + dq_3)*sin(q_1[k] + q_2[k] + q_3[k]) + dq_0)*cos(q_1[k] + q_2[k] + q_3[k]) + 2*b_3*(a_1*(ddq_1 + ddq_2)*cos(q_1[k] + q_2[k]) - a_1*(dq_1 + dq_2)**2*sin(q_1[k] + q_2[k]) + a_2*(ddq_1 + ddq_2)*cos(q_1[k] + q_2[k]) - a_2*(dq_1 + dq_2)**2*sin(q_1[k] + q_2[k]) + b_3*(ddq_1 + ddq_2 + ddq_3)*cos(q_1[k] + q_2[k] + q_3[k]) - b_3*(dq_1 + dq_2 + dq_3)**2*sin(q_1[k] + q_2[k] + q_3[k]))*cos(q_1[k] + q_2[k] + q_3[k]) - 2*b_3*(-a_1*(ddq_1 + ddq_2)*sin(q_1[k] + q_2[k]) - a_1*(dq_1 + dq_2)**2*cos(q_1[k] + q_2[k]) - a_2*(ddq_1 + ddq_2)*sin(q_1[k] + q_2[k]) - a_2*(dq_1 + dq_2)**2*cos(q_1[k] + q_2[k]) - b_3*(ddq_1 + ddq_2 + ddq_3)*sin(q_1[k] + q_2[k] + q_3[k]) - b_3*(dq_1 + dq_2 + dq_3)**2*cos(q_1[k] + q_2[k] + q_3[k]) + ddq_0)*sin(q_1[k] + q_2[k] + q_3[k])) + 0.5*m_4*((-2*a_1*(dq_1 + dq_2 + dq_3)*sin(q_1[k] + q_2[k] + q_3[k]) - 2*a_2*(dq_1 + dq_2 + dq_3)*sin(q_1[k] + q_2[k] + q_3[k]) - 2*a_3*(dq_1 + dq_2 + dq_3)*sin(q_1[k] + q_2[k] + q_3[k]) - 2*b_4*(dq_1 + dq_2 + dq_3 + dq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]))*(a_1*(dq_1 + dq_2 + dq_3)*cos(q_1[k] + q_2[k] + q_3[k]) + a_2*(dq_1 + dq_2 + dq_3)*cos(q_1[k] + q_2[k] + q_3[k]) + a_3*(dq_1 + dq_2 + dq_3)*cos(q_1[k] + q_2[k] + q_3[k]) + b_4*(dq_1 + dq_2 + dq_3 + dq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k])) + (-2*a_1*(dq_1 + dq_2 + dq_3)*cos(q_1[k] + q_2[k] + q_3[k]) - 2*a_2*(dq_1 + dq_2 + dq_3)*cos(q_1[k] + q_2[k] + q_3[k]) - 2*a_3*(dq_1 + dq_2 + dq_3)*cos(q_1[k] + q_2[k] + q_3[k]) - 2*b_4*(dq_1 + dq_2 + dq_3 + dq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]))*(-a_1*(dq_1 + dq_2 + dq_3)*sin(q_1[k] + q_2[k] + q_3[k]) - a_2*(dq_1 + dq_2 + dq_3)*sin(q_1[k] + q_2[k] + q_3[k]) - a_3*(dq_1 + dq_2 + dq_3)*sin(q_1[k] + q_2[k] + q_3[k]) - b_4*(dq_1 + dq_2 + dq_3 + dq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + dq_0)) - 9.81*m_4*(a_1*cos(q_1[k] + q_2[k] + q_3[k]) + a_2*cos(q_1[k] + q_2[k] + q_3[k]) + a_3*cos(q_1[k] + q_2[k] + q_3[k]) + b_4*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k])) - 0.5*m_4*((-2*a_1*sin(q_1[k] + q_2[k] + q_3[k]) - 2*a_2*sin(q_1[k] + q_2[k] + q_3[k]) - 2*a_3*sin(q_1[k] + q_2[k] + q_3[k]) - 2*b_4*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]))*(-a_1*(ddq_1 + ddq_2 + ddq_3)*sin(q_1[k] + q_2[k] + q_3[k]) - a_1*(dq_1 + dq_2 + dq_3)**2*cos(q_1[k] + q_2[k] + q_3[k]) - a_2*(ddq_1 + ddq_2 + ddq_3)*sin(q_1[k] + q_2[k] + q_3[k]) - a_2*(dq_1 + dq_2 + dq_3)**2*cos(q_1[k] + q_2[k] + q_3[k]) - a_3*(ddq_1 + ddq_2 + ddq_3)*sin(q_1[k] + q_2[k] + q_3[k]) - a_3*(dq_1 + dq_2 + dq_3)**2*cos(q_1[k] + q_2[k] + q_3[k]) - b_4*(ddq_1 + ddq_2 + ddq_3 + ddq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - b_4*(dq_1 + dq_2 + dq_3 + dq_4)**2*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + ddq_0) + (2*a_1*cos(q_1[k] + q_2[k] + q_3[k]) + 2*a_2*cos(q_1[k] + q_2[k] + q_3[k]) + 2*a_3*cos(q_1[k] + q_2[k] + q_3[k]) + 2*b_4*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]))*(a_1*(ddq_1 + ddq_2 + ddq_3)*cos(q_1[k] + q_2[k] + q_3[k]) - a_1*(dq_1 + dq_2 + dq_3)**2*sin(q_1[k] + q_2[k] + q_3[k]) + a_2*(ddq_1 + ddq_2 + ddq_3)*cos(q_1[k] + q_2[k] + q_3[k]) - a_2*(dq_1 + dq_2 + dq_3)**2*sin(q_1[k] + q_2[k] + q_3[k]) + a_3*(ddq_1 + ddq_2 + ddq_3)*cos(q_1[k] + q_2[k] + q_3[k]) - a_3*(dq_1 + dq_2 + dq_3)**2*sin(q_1[k] + q_2[k] + q_3[k]) + b_4*(ddq_1 + ddq_2 + ddq_3 + ddq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - b_4*(dq_1 + dq_2 + dq_3 + dq_4)**2*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k])) + (-2*a_1*(dq_1 + dq_2 + dq_3)*sin(q_1[k] + q_2[k] + q_3[k]) - 2*a_2*(dq_1 + dq_2 + dq_3)*sin(q_1[k] + q_2[k] + q_3[k]) - 2*a_3*(dq_1 + dq_2 + dq_3)*sin(q_1[k] + q_2[k] + q_3[k]) - 2*b_4*(dq_1 + dq_2 + dq_3 + dq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]))*(a_1*(dq_1 + dq_2 + dq_3)*cos(q_1[k] + q_2[k] + q_3[k]) + a_2*(dq_1 + dq_2 + dq_3)*cos(q_1[k] + q_2[k] + q_3[k]) + a_3*(dq_1 + dq_2 + dq_3)*cos(q_1[k] + q_2[k] + q_3[k]) + b_4*(dq_1 + dq_2 + dq_3 + dq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k])) + (-2*a_1*(dq_1 + dq_2 + dq_3)*cos(q_1[k] + q_2[k] + q_3[k]) - 2*a_2*(dq_1 + dq_2 + dq_3)*cos(q_1[k] + q_2[k] + q_3[k]) - 2*a_3*(dq_1 + dq_2 + dq_3)*cos(q_1[k] + q_2[k] + q_3[k]) - 2*b_4*(dq_1 + dq_2 + dq_3 + dq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]))*(-a_1*(dq_1 + dq_2 + dq_3)*sin(q_1[k] + q_2[k] + q_3[k]) - a_2*(dq_1 + dq_2 + dq_3)*sin(q_1[k] + q_2[k] + q_3[k]) - a_3*(dq_1 + dq_2 + dq_3)*sin(q_1[k] + q_2[k] + q_3[k]) - b_4*(dq_1 + dq_2 + dq_3 + dq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + dq_0)) + 0.5*m_5*((-2*a_1*(dq_1 + dq_2 + dq_3 + dq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - 2*a_2*(dq_1 + dq_2 + dq_3 + dq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - 2*a_3*(dq_1 + dq_2 + dq_3 + dq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - 2*a_4*(dq_1 + dq_2 + dq_3 + dq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - 2*b_5*(dq_1 + dq_2 + dq_3 + dq_4 + dq_5)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k] + q_5[k]))*(a_1*(dq_1 + dq_2 + dq_3 + dq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + a_2*(dq_1 + dq_2 + dq_3 + dq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + a_3*(dq_1 + dq_2 + dq_3 + dq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + a_4*(dq_1 + dq_2 + dq_3 + dq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + b_5*(dq_1 + dq_2 + dq_3 + dq_4 + dq_5)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k] + q_5[k])) + (-2*a_1*(dq_1 + dq_2 + dq_3 + dq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - 2*a_2*(dq_1 + dq_2 + dq_3 + dq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - 2*a_3*(dq_1 + dq_2 + dq_3 + dq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - 2*a_4*(dq_1 + dq_2 + dq_3 + dq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - 2*b_5*(dq_1 + dq_2 + dq_3 + dq_4 + dq_5)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k] + q_5[k]))*(-a_1*(dq_1 + dq_2 + dq_3 + dq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - a_2*(dq_1 + dq_2 + dq_3 + dq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - a_3*(dq_1 + dq_2 + dq_3 + dq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - a_4*(dq_1 + dq_2 + dq_3 + dq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - b_5*(dq_1 + dq_2 + dq_3 + dq_4 + dq_5)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k] + q_5[k]) + dq_0)) - 0.5*m_5*((-2*a_1*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - 2*a_2*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - 2*a_3*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - 2*a_4*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - 2*b_5*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k] + q_5[k]))*(-a_1*(ddq_1 + ddq_2 + ddq_3 + ddq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - a_1*(dq_1 + dq_2 + dq_3 + dq_4)**2*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - a_2*(ddq_1 + ddq_2 + ddq_3 + ddq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - a_2*(dq_1 + dq_2 + dq_3 + dq_4)**2*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - a_3*(ddq_1 + ddq_2 + ddq_3 + ddq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - a_3*(dq_1 + dq_2 + dq_3 + dq_4)**2*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - a_4*(ddq_1 + ddq_2 + ddq_3 + ddq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - a_4*(dq_1 + dq_2 + dq_3 + dq_4)**2*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - b_5*(ddq_1 + ddq_2 + ddq_3 + ddq_4 + ddq_5)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k] + q_5[k]) - b_5*(dq_1 + dq_2 + dq_3 + dq_4 + dq_5)**2*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k] + q_5[k]) + ddq_0) + (2*a_1*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + 2*a_2*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + 2*a_3*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + 2*a_4*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + 2*b_5*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k] + q_5[k]))*(a_1*(ddq_1 + ddq_2 + ddq_3 + ddq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - a_1*(dq_1 + dq_2 + dq_3 + dq_4)**2*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + a_2*(ddq_1 + ddq_2 + ddq_3 + ddq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - a_2*(dq_1 + dq_2 + dq_3 + dq_4)**2*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + a_3*(ddq_1 + ddq_2 + ddq_3 + ddq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - a_3*(dq_1 + dq_2 + dq_3 + dq_4)**2*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + a_4*(ddq_1 + ddq_2 + ddq_3 + ddq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - a_4*(dq_1 + dq_2 + dq_3 + dq_4)**2*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + b_5*(ddq_1 + ddq_2 + ddq_3 + ddq_4 + ddq_5)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k] + q_5[k]) - b_5*(dq_1 + dq_2 + dq_3 + dq_4 + dq_5)**2*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k] + q_5[k])) + (-2*a_1*(dq_1 + dq_2 + dq_3 + dq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - 2*a_2*(dq_1 + dq_2 + dq_3 + dq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - 2*a_3*(dq_1 + dq_2 + dq_3 + dq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - 2*a_4*(dq_1 + dq_2 + dq_3 + dq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - 2*b_5*(dq_1 + dq_2 + dq_3 + dq_4 + dq_5)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k] + q_5[k]))*(a_1*(dq_1 + dq_2 + dq_3 + dq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + a_2*(dq_1 + dq_2 + dq_3 + dq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + a_3*(dq_1 + dq_2 + dq_3 + dq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + a_4*(dq_1 + dq_2 + dq_3 + dq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + b_5*(dq_1 + dq_2 + dq_3 + dq_4 + dq_5)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k] + q_5[k])) + (-2*a_1*(dq_1 + dq_2 + dq_3 + dq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - 2*a_2*(dq_1 + dq_2 + dq_3 + dq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - 2*a_3*(dq_1 + dq_2 + dq_3 + dq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - 2*a_4*(dq_1 + dq_2 + dq_3 + dq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - 2*b_5*(dq_1 + dq_2 + dq_3 + dq_4 + dq_5)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k] + q_5[k]))*(-a_1*(dq_1 + dq_2 + dq_3 + dq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - a_2*(dq_1 + dq_2 + dq_3 + dq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - a_3*(dq_1 + dq_2 + dq_3 + dq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - a_4*(dq_1 + dq_2 + dq_3 + dq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - b_5*(dq_1 + dq_2 + dq_3 + dq_4 + dq_5)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k] + q_5[k]) + dq_0)) - 9.81*m_5*(a_1*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + a_2*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + a_3*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + a_4*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + b_5*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k] + q_5[k]))
        r_4 = -0.5*I_4*(2*ddq_1 + 2*ddq_2 + 2*ddq_3 + 2*ddq_4) - 0.5*I_5*(2*ddq_1 + 2*ddq_2 + 2*ddq_3 + 2*ddq_4 + 2*ddq_5) - 9.81*b_4*m_4*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + 0.5*m_4*(-2*b_4*(dq_1 + dq_2 + dq_3 + dq_4)*(a_1*(dq_1 + dq_2 + dq_3)*cos(q_1[k] + q_2[k] + q_3[k]) + a_2*(dq_1 + dq_2 + dq_3)*cos(q_1[k] + q_2[k] + q_3[k]) + a_3*(dq_1 + dq_2 + dq_3)*cos(q_1[k] + q_2[k] + q_3[k]) + b_4*(dq_1 + dq_2 + dq_3 + dq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]))*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - 2*b_4*(dq_1 + dq_2 + dq_3 + dq_4)*(-a_1*(dq_1 + dq_2 + dq_3)*sin(q_1[k] + q_2[k] + q_3[k]) - a_2*(dq_1 + dq_2 + dq_3)*sin(q_1[k] + q_2[k] + q_3[k]) - a_3*(dq_1 + dq_2 + dq_3)*sin(q_1[k] + q_2[k] + q_3[k]) - b_4*(dq_1 + dq_2 + dq_3 + dq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + dq_0)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k])) - 0.5*m_4*(-2*b_4*(dq_1 + dq_2 + dq_3 + dq_4)*(a_1*(dq_1 + dq_2 + dq_3)*cos(q_1[k] + q_2[k] + q_3[k]) + a_2*(dq_1 + dq_2 + dq_3)*cos(q_1[k] + q_2[k] + q_3[k]) + a_3*(dq_1 + dq_2 + dq_3)*cos(q_1[k] + q_2[k] + q_3[k]) + b_4*(dq_1 + dq_2 + dq_3 + dq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]))*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - 2*b_4*(dq_1 + dq_2 + dq_3 + dq_4)*(-a_1*(dq_1 + dq_2 + dq_3)*sin(q_1[k] + q_2[k] + q_3[k]) - a_2*(dq_1 + dq_2 + dq_3)*sin(q_1[k] + q_2[k] + q_3[k]) - a_3*(dq_1 + dq_2 + dq_3)*sin(q_1[k] + q_2[k] + q_3[k]) - b_4*(dq_1 + dq_2 + dq_3 + dq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + dq_0)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + 2*b_4*(a_1*(ddq_1 + ddq_2 + ddq_3)*cos(q_1[k] + q_2[k] + q_3[k]) - a_1*(dq_1 + dq_2 + dq_3)**2*sin(q_1[k] + q_2[k] + q_3[k]) + a_2*(ddq_1 + ddq_2 + ddq_3)*cos(q_1[k] + q_2[k] + q_3[k]) - a_2*(dq_1 + dq_2 + dq_3)**2*sin(q_1[k] + q_2[k] + q_3[k]) + a_3*(ddq_1 + ddq_2 + ddq_3)*cos(q_1[k] + q_2[k] + q_3[k]) - a_3*(dq_1 + dq_2 + dq_3)**2*sin(q_1[k] + q_2[k] + q_3[k]) + b_4*(ddq_1 + ddq_2 + ddq_3 + ddq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - b_4*(dq_1 + dq_2 + dq_3 + dq_4)**2*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]))*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - 2*b_4*(-a_1*(ddq_1 + ddq_2 + ddq_3)*sin(q_1[k] + q_2[k] + q_3[k]) - a_1*(dq_1 + dq_2 + dq_3)**2*cos(q_1[k] + q_2[k] + q_3[k]) - a_2*(ddq_1 + ddq_2 + ddq_3)*sin(q_1[k] + q_2[k] + q_3[k]) - a_2*(dq_1 + dq_2 + dq_3)**2*cos(q_1[k] + q_2[k] + q_3[k]) - a_3*(ddq_1 + ddq_2 + ddq_3)*sin(q_1[k] + q_2[k] + q_3[k]) - a_3*(dq_1 + dq_2 + dq_3)**2*cos(q_1[k] + q_2[k] + q_3[k]) - b_4*(ddq_1 + ddq_2 + ddq_3 + ddq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - b_4*(dq_1 + dq_2 + dq_3 + dq_4)**2*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + ddq_0)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k])) + 0.5*m_5*((-2*a_1*(dq_1 + dq_2 + dq_3 + dq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - 2*a_2*(dq_1 + dq_2 + dq_3 + dq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - 2*a_3*(dq_1 + dq_2 + dq_3 + dq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - 2*a_4*(dq_1 + dq_2 + dq_3 + dq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - 2*b_5*(dq_1 + dq_2 + dq_3 + dq_4 + dq_5)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k] + q_5[k]))*(a_1*(dq_1 + dq_2 + dq_3 + dq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + a_2*(dq_1 + dq_2 + dq_3 + dq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + a_3*(dq_1 + dq_2 + dq_3 + dq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + a_4*(dq_1 + dq_2 + dq_3 + dq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + b_5*(dq_1 + dq_2 + dq_3 + dq_4 + dq_5)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k] + q_5[k])) + (-2*a_1*(dq_1 + dq_2 + dq_3 + dq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - 2*a_2*(dq_1 + dq_2 + dq_3 + dq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - 2*a_3*(dq_1 + dq_2 + dq_3 + dq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - 2*a_4*(dq_1 + dq_2 + dq_3 + dq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - 2*b_5*(dq_1 + dq_2 + dq_3 + dq_4 + dq_5)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k] + q_5[k]))*(-a_1*(dq_1 + dq_2 + dq_3 + dq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - a_2*(dq_1 + dq_2 + dq_3 + dq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - a_3*(dq_1 + dq_2 + dq_3 + dq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - a_4*(dq_1 + dq_2 + dq_3 + dq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - b_5*(dq_1 + dq_2 + dq_3 + dq_4 + dq_5)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k] + q_5[k]) + dq_0)) - 0.5*m_5*((-2*a_1*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - 2*a_2*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - 2*a_3*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - 2*a_4*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - 2*b_5*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k] + q_5[k]))*(-a_1*(ddq_1 + ddq_2 + ddq_3 + ddq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - a_1*(dq_1 + dq_2 + dq_3 + dq_4)**2*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - a_2*(ddq_1 + ddq_2 + ddq_3 + ddq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - a_2*(dq_1 + dq_2 + dq_3 + dq_4)**2*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - a_3*(ddq_1 + ddq_2 + ddq_3 + ddq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - a_3*(dq_1 + dq_2 + dq_3 + dq_4)**2*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - a_4*(ddq_1 + ddq_2 + ddq_3 + ddq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - a_4*(dq_1 + dq_2 + dq_3 + dq_4)**2*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - b_5*(ddq_1 + ddq_2 + ddq_3 + ddq_4 + ddq_5)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k] + q_5[k]) - b_5*(dq_1 + dq_2 + dq_3 + dq_4 + dq_5)**2*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k] + q_5[k]) + ddq_0) + (2*a_1*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + 2*a_2*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + 2*a_3*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + 2*a_4*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + 2*b_5*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k] + q_5[k]))*(a_1*(ddq_1 + ddq_2 + ddq_3 + ddq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - a_1*(dq_1 + dq_2 + dq_3 + dq_4)**2*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + a_2*(ddq_1 + ddq_2 + ddq_3 + ddq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - a_2*(dq_1 + dq_2 + dq_3 + dq_4)**2*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + a_3*(ddq_1 + ddq_2 + ddq_3 + ddq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - a_3*(dq_1 + dq_2 + dq_3 + dq_4)**2*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + a_4*(ddq_1 + ddq_2 + ddq_3 + ddq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - a_4*(dq_1 + dq_2 + dq_3 + dq_4)**2*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + b_5*(ddq_1 + ddq_2 + ddq_3 + ddq_4 + ddq_5)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k] + q_5[k]) - b_5*(dq_1 + dq_2 + dq_3 + dq_4 + dq_5)**2*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k] + q_5[k])) + (-2*a_1*(dq_1 + dq_2 + dq_3 + dq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - 2*a_2*(dq_1 + dq_2 + dq_3 + dq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - 2*a_3*(dq_1 + dq_2 + dq_3 + dq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - 2*a_4*(dq_1 + dq_2 + dq_3 + dq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - 2*b_5*(dq_1 + dq_2 + dq_3 + dq_4 + dq_5)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k] + q_5[k]))*(a_1*(dq_1 + dq_2 + dq_3 + dq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + a_2*(dq_1 + dq_2 + dq_3 + dq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + a_3*(dq_1 + dq_2 + dq_3 + dq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + a_4*(dq_1 + dq_2 + dq_3 + dq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + b_5*(dq_1 + dq_2 + dq_3 + dq_4 + dq_5)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k] + q_5[k])) + (-2*a_1*(dq_1 + dq_2 + dq_3 + dq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - 2*a_2*(dq_1 + dq_2 + dq_3 + dq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - 2*a_3*(dq_1 + dq_2 + dq_3 + dq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - 2*a_4*(dq_1 + dq_2 + dq_3 + dq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - 2*b_5*(dq_1 + dq_2 + dq_3 + dq_4 + dq_5)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k] + q_5[k]))*(-a_1*(dq_1 + dq_2 + dq_3 + dq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - a_2*(dq_1 + dq_2 + dq_3 + dq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - a_3*(dq_1 + dq_2 + dq_3 + dq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - a_4*(dq_1 + dq_2 + dq_3 + dq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - b_5*(dq_1 + dq_2 + dq_3 + dq_4 + dq_5)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k] + q_5[k]) + dq_0)) - 9.81*m_5*(a_1*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + a_2*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + a_3*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + a_4*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + b_5*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k] + q_5[k]))
        r_5 = -0.5*I_5*(2*ddq_1 + 2*ddq_2 + 2*ddq_3 + 2*ddq_4 + 2*ddq_5) - 9.81*b_5*m_5*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k] + q_5[k]) + 0.5*m_5*(-2*b_5*(dq_1 + dq_2 + dq_3 + dq_4 + dq_5)*(a_1*(dq_1 + dq_2 + dq_3 + dq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + a_2*(dq_1 + dq_2 + dq_3 + dq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + a_3*(dq_1 + dq_2 + dq_3 + dq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + a_4*(dq_1 + dq_2 + dq_3 + dq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + b_5*(dq_1 + dq_2 + dq_3 + dq_4 + dq_5)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k] + q_5[k]))*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k] + q_5[k]) - 2*b_5*(dq_1 + dq_2 + dq_3 + dq_4 + dq_5)*(-a_1*(dq_1 + dq_2 + dq_3 + dq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - a_2*(dq_1 + dq_2 + dq_3 + dq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - a_3*(dq_1 + dq_2 + dq_3 + dq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - a_4*(dq_1 + dq_2 + dq_3 + dq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - b_5*(dq_1 + dq_2 + dq_3 + dq_4 + dq_5)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k] + q_5[k]) + dq_0)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k] + q_5[k])) - 0.5*m_5*(-2*b_5*(dq_1 + dq_2 + dq_3 + dq_4 + dq_5)*(a_1*(dq_1 + dq_2 + dq_3 + dq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + a_2*(dq_1 + dq_2 + dq_3 + dq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + a_3*(dq_1 + dq_2 + dq_3 + dq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + a_4*(dq_1 + dq_2 + dq_3 + dq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + b_5*(dq_1 + dq_2 + dq_3 + dq_4 + dq_5)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k] + q_5[k]))*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k] + q_5[k]) - 2*b_5*(dq_1 + dq_2 + dq_3 + dq_4 + dq_5)*(-a_1*(dq_1 + dq_2 + dq_3 + dq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - a_2*(dq_1 + dq_2 + dq_3 + dq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - a_3*(dq_1 + dq_2 + dq_3 + dq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - a_4*(dq_1 + dq_2 + dq_3 + dq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - b_5*(dq_1 + dq_2 + dq_3 + dq_4 + dq_5)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k] + q_5[k]) + dq_0)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k] + q_5[k]) + 2*b_5*(a_1*(ddq_1 + ddq_2 + ddq_3 + ddq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - a_1*(dq_1 + dq_2 + dq_3 + dq_4)**2*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + a_2*(ddq_1 + ddq_2 + ddq_3 + ddq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - a_2*(dq_1 + dq_2 + dq_3 + dq_4)**2*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + a_3*(ddq_1 + ddq_2 + ddq_3 + ddq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - a_3*(dq_1 + dq_2 + dq_3 + dq_4)**2*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + a_4*(ddq_1 + ddq_2 + ddq_3 + ddq_4)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - a_4*(dq_1 + dq_2 + dq_3 + dq_4)**2*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) + b_5*(ddq_1 + ddq_2 + ddq_3 + ddq_4 + ddq_5)*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k] + q_5[k]) - b_5*(dq_1 + dq_2 + dq_3 + dq_4 + dq_5)**2*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k] + q_5[k]))*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k] + q_5[k]) - 2*b_5*(-a_1*(ddq_1 + ddq_2 + ddq_3 + ddq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - a_1*(dq_1 + dq_2 + dq_3 + dq_4)**2*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - a_2*(ddq_1 + ddq_2 + ddq_3 + ddq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - a_2*(dq_1 + dq_2 + dq_3 + dq_4)**2*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - a_3*(ddq_1 + ddq_2 + ddq_3 + ddq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - a_3*(dq_1 + dq_2 + dq_3 + dq_4)**2*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - a_4*(ddq_1 + ddq_2 + ddq_3 + ddq_4)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - a_4*(dq_1 + dq_2 + dq_3 + dq_4)**2*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k]) - b_5*(ddq_1 + ddq_2 + ddq_3 + ddq_4 + ddq_5)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k] + q_5[k]) - b_5*(dq_1 + dq_2 + dq_3 + dq_4 + dq_5)**2*cos(q_1[k] + q_2[k] + q_3[k] + q_4[k] + q_5[k]) + ddq_0)*sin(q_1[k] + q_2[k] + q_3[k] + q_4[k] + q_5[k]))

        g = casadi.vertcat(g,
            r_0,
            r_1,
            r_2,
            r_3,
            r_4,
            r_5
            )
        g_lb = casadi.vertcat(g_lb,0,0,0,0,0,0)
        g_ub = casadi.vertcat(g_ub,0,0,0,0,0,0)

# objective function ----------------------------------------------------------

f=h
for k in range(n):
    f+=pow(q_0[k],2)
    f+=1E3*pow(a_1*casadi.cos(q_1[k])\
        +a_2*casadi.cos(q_1[k]+q_2[k])\
        +a_3*casadi.cos(q_1[k]+q_2[k]+q_3[k])\
        +a_4*casadi.cos(q_1[k]+q_2[k]+q_3[k]+q_4[k])\
        +a_5*casadi.cos(q_1[k]+q_2[k]+q_3[k]+q_4[k]+q_5[k]),2)
    f+=1E3*pow(a_1*casadi.sin(q_1[k])\
        +a_2*casadi.sin(q_1[k]+q_2[k])\
        +a_3*casadi.sin(q_1[k]+q_2[k]+q_3[k])\
        +a_4*casadi.sin(q_1[k]+q_2[k]+q_3[k]+q_4[k])\
        +a_5*casadi.sin(q_1[k]+q_2[k]+q_3[k]+q_4[k]+q_5[k])\
        -a_1-a_2-a_3-a_4-a_5,2)
    f+=u[k]**2
    if k < n-1:
        f+= 1E10*pow((q_0[k+1]-q_0[k])/h,2)
        f+= pow((q_1[k+1]-q_1[k])/h,2)
        f+= pow((q_2[k+1]-q_2[k])/h,2)
        f+= pow((q_3[k+1]-q_3[k])/h,2)
        f+= pow((q_4[k+1]-q_4[k])/h,2)
        f+= pow((q_5[k+1]-q_5[k])/h,2)
        if k > 0:
            f+= 1E10*pow((q_0[k+1]-2*q_0[k]+q_0[k-1])/pow(h,2),2)
            f+= pow((q_1[k+1]-2*q_1[k]+q_1[k-1])/pow(h,2),2)
            f+= pow((q_2[k+1]-2*q_2[k]+q_2[k-1])/pow(h,2),2)
            f+= pow((q_3[k+1]-2*q_3[k]+q_3[k-1])/pow(h,2),2)
            f+= pow((q_4[k+1]-2*q_4[k]+q_4[k-1])/pow(h,2),2)
            f+= pow((q_5[k+1]-2*q_5[k]+q_5[k-1])/pow(h,2),2)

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
q_2_opt = []
q_3_opt = []
q_4_opt = []
q_5_opt = []
u_opt   = []
for k in range(n):
    t_opt.append(k*d[h])
    q_0_opt.append(d[q_0[k]])
    q_1_opt.append(d[q_1[k]])
    q_2_opt.append(d[q_2[k]])
    q_3_opt.append(d[q_3[k]])
    q_4_opt.append(d[q_4[k]])
    q_5_opt.append(d[q_5[k]])
    u_opt.append(d[u[k]])

print('h = ',d[h])

# visualization ----------------------------------------------------------------

import matplotlib.pyplot as plt

fig, ax = plt.subplots(7, 1,figsize=(10,90/16.0), dpi=200)

ax[0].plot(t_opt,q_0_opt,'.-k')
ax[0].set(ylabel=r'$x$')
ax[0].set_xticks([])

ax[1].plot(t_opt,q_1_opt,'.-k')
ax[1].set(ylabel=r'$\theta_1$')
ax[1].set_xticks([])

ax[2].plot(t_opt,q_2_opt,'.-k')
ax[2].set(ylabel=r'$\theta_2$')
ax[2].set_xticks([])

ax[3].plot(t_opt,q_3_opt,'.-k')
ax[3].set(ylabel=r'$\theta_3$')
ax[3].set_xticks([])

ax[4].plot(t_opt,q_4_opt,'.-k')
ax[4].set(ylabel=r'$\theta_4$')
ax[4].set_xticks([])

ax[5].plot(t_opt,q_5_opt,'.-k')
ax[5].set(ylabel=r'$\theta_5$')
ax[5].set_xticks([])

ax[6].plot(t_opt,u_opt,'.-k')
ax[6].set(xlabel='t')
ax[6].set(ylabel=r'$u$')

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
        x,theta_1,theta_2, theta_3, theta_4, theta_5 =\
            (q_0_opt[k],q_1_opt[k],q_2_opt[k],q_3_opt[k],q_4_opt[k],q_5_opt[k])
        x_0,y_0 = (x,0)
        x_1,y_1 = (x+a_1*math.cos(theta_1),a_1*math.sin(theta_1))
        x_2,y_2 =   (
            x+a_1*math.cos(theta_1)+a_2*math.cos(theta_1+theta_2),
            a_1*math.sin(theta_1)+a_2*math.sin(theta_1+theta_2)
                    )
        x_3,y_3 =   (
            x+a_1*math.cos(theta_1)+a_2*math.cos(theta_1+theta_2)\
                +a_3*math.cos(theta_1+theta_2+theta_3),
            a_1*math.sin(theta_1)+a_2*math.sin(theta_1+theta_2)\
                +a_3*math.sin(theta_1+theta_2+theta_3)
                    )
        x_4,y_4 =   (
            x+a_1*math.cos(theta_1)+a_2*math.cos(theta_1+theta_2)\
                +a_3*math.cos(theta_1+theta_2+theta_3)\
                +a_4*math.cos(theta_1+theta_2+theta_3+theta_4),
            a_1*math.sin(theta_1)+a_2*math.sin(theta_1+theta_2)\
                +a_3*math.sin(theta_1+theta_2+theta_3)\
                +a_4*math.sin(theta_1+theta_2+theta_3+theta_4)
                    )
        x_5,y_5 =   (
            x+a_1*math.cos(theta_1)\
                +a_2*math.cos(theta_1+theta_2)\
                +a_3*math.cos(theta_1+theta_2+theta_3)\
                +a_4*math.cos(theta_1+theta_2+theta_3+theta_4)\
                +a_5*math.cos(theta_1+theta_2+theta_3+theta_4+theta_5),
            a_1*math.sin(theta_1)\
                +a_2*math.sin(theta_1+theta_2)\
                +a_3*math.sin(theta_1+theta_2+theta_3)\
                +a_4*math.sin(theta_1+theta_2+theta_3+theta_4)\
                +a_5*math.sin(theta_1+theta_2+theta_3+theta_4+theta_5)
                    )

        plt.plot([x_0,x_1],[y_0,y_1], 'k')
        plt.plot([x_1,x_2],[y_1,y_2], 'k')
        plt.plot([x_2,x_3],[y_2,y_3], 'k')
        plt.plot([x_3,x_4],[y_3,y_4], 'k')
        plt.plot([x_4,x_5],[y_4,y_5], 'k')
        plt.plot([-x_max,x_max],[0,0],'k')

        r = 0.1
        plt.plot([-x_max,-x_max],[-r,r],'k')
        plt.plot([x_max,x_max],[-r,r],'k')
        rect = Rectangle((x-r,-r),2*r,2*r,facecolor='black')
        ax.add_patch(rect)
        circ = plt.Circle((x_1,y_1),r, color='k', fill=True)
        ax.add_patch(circ)
        circ = plt.Circle((x_2,y_2),r, color='k', fill=True)
        ax.add_patch(circ)
        circ = plt.Circle((x_3,y_3),r, color='k', fill=True)
        ax.add_patch(circ)
        circ = plt.Circle((x_4,y_4),r, color='k', fill=True)
        ax.add_patch(circ)
        circ = plt.Circle((x_5,y_5),r, color='k', fill=True)
        ax.add_patch(circ)
        
        l = (x_max+a_1+a_2+a_3+a_4+a_5)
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