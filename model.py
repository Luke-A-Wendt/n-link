import sympy as sym

n = 1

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

zero = 0*q[0](t)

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

T = 0
T_list = []
for k in range(n+1):
    T_k = (1/2) * m[k] * ( pow(p_x[k].diff(t),2) + pow(p_y[k].diff(t),2) )
    S = 0
    for j in range(1,k+1):
        S += q[j](t).diff(t) # theta_i'
    T_k += (1/2) * I[k] * pow(S,2)
    T += T_k
    T_list.append(T_k)

V = 0
V_list = []
for k in range(n+1):
    V_k = 9.81 * m[k] * p_y[k]
    V += V_k
    V_list.append(V_k)

L_list = []
for k in range(n+1):
    L_k = sym.simplify(T_list[k]-V_list[k])
    L_list.append(sym.simplify(L_k))

L = sym.simplify(T-V)

def EL(L,q):# e.g., q_k = x(t)
    r = []
    for k in range(len(q)):
        r.append(\
            sym.simplify(\
                L.diff(q[k](t))\
                    -(\
                        L.diff(q[k](t).diff(t))\
                            ).diff(t)))
    return r

# r_list = []
# for L_k in L_list:
#     r_list.append(EL(L_k,q))

r = EL(L,q)

r[0] += sym.Symbol('u[k]')

#  print model
# ------------------------------------------------------------------------------

q_ = []
dq_ = []
ddq_ = []
for j in range(n+1):
    q_.append(sym.Symbol('q_'+str(j)+'[k]'))
    dq_.append(sym.Symbol('(q_'+str(j)+'[k+1]-q_'+str(j)+'[k])/h'))
    ddq_.append(sym.Symbol('(2*q_'+str(j)+'[k]-q_'+str(j)+'[k-1]-q_'+str(j)+'[k+1])/pow(h,2)'))

for j in range(n+1):
    for k in range(n+1):

        r[j] = r[j].subs(sym.Derivative(q[k](t),(t,2)),ddq_[k])
        r[j] = r[j].subs(sym.Derivative(q[k](t),(t,1)),dq_[k])
        r[j] = r[j].subs(q[k](t),q_[k])

        p_x[j] = p_x[j].subs(q[k](t),q_[k])
        p_y[j] = p_y[j].subs(q[k](t),q_[k])

        L_list[j] = L_list[j].subs(sym.Derivative(q[k](t),(t,2)),ddq_[k])
        L_list[j] = L_list[j].subs(sym.Derivative(q[k](t),(t,1)),dq_[k])
        L_list[j] = L_list[j].subs(q[k](t),q_[k])

        # for i in range(n+1):

        #     r_list[j][i] =\
        #         r_list[j][i].subs(sym.Derivative(q[k](t),(t,2)),ddq_[k])
        #     r_list[j][i] =\
        #         r_list[j][i].subs(sym.Derivative(q[k](t),(t,1)),dq_[k])
        #     r_list[j][i] =\
        #         r_list[j][i].subs(q[k](t),q_[k])

f = open('model.txt','a')

f.write(str(n)+'-link model '+'-'*80+'\n'*2)

for k in range(n+1):
    f.write('p_x_'+str(k)+' = '+str(p_x[k]) + '\n'*2)
    f.write('p_y_'+str(k)+' = '+str(p_y[k]) + '\n'*2)

for k in range(n+1):
    f.write('L_'+str(k)+' = '+str(L_list[k]) + '\n'*2)

# for j in range(n+1):
#     for k in range(n+1):
#         f.write('r['+str(j)+']['+str(k)+'] = '+str(r_list[j][k]) + '\n'*2)
#         f.write('r['+str(j)+']['+str(k)+'] = '+str(r_list[j][k]) + '\n'*2)

for k in range(len(r)):
    f.write('r_'+str(k)+' = ')
    f.write(str(r[k]))
    f.write('\n'*2)

f.close()