import sympy as sym

'''
model_0 used relative angles between linkages.  This resulted in trig functions
composed of sums of relative angles, which made the EOM larger than necessary.

changes
    • p_x = x + sum_j a_j * cos(theta_j)
    • p_y = sum_j a_j * sin(theta_j)
    • T_rot = sum_j I_j/2 * theta_dot_j^2

'''

n = 6

m = []
I = []
a = []
b = []

for k in range(n+1):
    m.append(sym.Symbol('m_'+str(k)))
    a.append(sym.Symbol('a_'+str(k)))
    b.append(sym.Symbol('b_'+str(k)))
    I.append(sym.Symbol('I_'+str(k)))

t = sym.Symbol('t')

q = []
for k in range(n+1): # q = [ x, theta ]
    q.append(sym.symbols('q_'+str(k),cls=sym.Function))

def qstr(eqn,n):
    q_ = []
    dq_ = []
    ddq_ = []
    for j in range(n+1):
        q_.append(sym.Symbol('q_'+str(j)+'[k]'))
        dq_.append(sym.Symbol('dq_'+str(j)))
        ddq_.append(sym.Symbol('ddq_'+str(j)))
    for k in range(n+1):
        eqn = eqn.subs(sym.Derivative(q[k](t),(t,2)),ddq_[k])
        eqn = eqn.subs(sym.Derivative(q[k](t),(t,1)),dq_[k])
        eqn = eqn.subs(q[k](t),q_[k])
    eqn = eqn.subs(1.0,1)
    return str(eqn)

zero = 0*q[0](t)

# position
p_x = [q[0](t)]
p_y = [zero]
for j in range(1,n+1):
    s_x = q[0](t)
    s_y = zero
    for i in range(1,j):
        s_x += a[i]*sym.cos(q[i](t))
        s_y += a[i]*sym.sin(q[i](t))
    s_x += b[j]*sym.cos(q[j](t))
    s_y += b[j]*sym.sin(q[j](t))
    p_x.append(s_x)
    p_y.append(s_y)

print(p_x)
print(p_y)

print('computed p')

# kinentic
T = 0
for k in range(n+1):
    T_trans_k = (1/2) * m[k] * ( pow(p_x[k].diff(t),2) + pow(p_y[k].diff(t),2) )
    T += T_trans_k
for k in range(1,n+1):
    T_rot_k = (1/2) * I[k] * pow(q[k](t).diff(t),2)
    T += T_rot_k

print('computed T')

# potential
V = 0
for k in range(n+1):
    V_k = 9.81 * m[k] * p_y[k]
    V += V_k

print('computed V')

L = T-V

print('computed L')

# compute EL
def EL(L,q):# e.g., q_k = x(t)
    r = []
    for k in range(len(q)):
        r_ = L.diff(q[k](t))\
            -(L.diff(q[k](t).diff(t))).diff(t)
        # r_ = sym.simplify(r_)
        r.append(r_)
        print('computed r_'+str(k))
    return r
r = EL(L,q)
r[0] += sym.Symbol('u[k]')

# print
f = open('model.txt','a')
f.write('_'*80+'\n'*2)
f.write('n = '+str(n)+'\n'*2)
for k in range(n+1):
    f.write('p_x_'+str(k)+' = '+qstr(p_x[k],n) + '\n'*2)
for k in range(n+1):
    f.write('p_y_'+str(k)+' = '+qstr(p_y[k],n) + '\n'*2)
for k in range(n+1):
    f.write('r_'+str(k)+' = '+qstr(r[k],n)+'\n'*2)
f.close()