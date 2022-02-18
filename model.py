# ------------------------------------------------------------------------------
import sympy as sym

def print_model(n):

    m = []
    I = []
    a = []

    for k in range(n+1):
        m.append(sym.Symbol('m_'+str(k)))
        a.append(sym.Symbol('a_'+str(k)))
        I.append(m[k]*pow(a[k],2))# I = m*a^2 <-- add a_cm[k] and I[k]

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
        for i in range(1,j+1):
            s_x += a[i]*sym.cos(q[i](t))
            s_y += a[i]*sym.sin(q[i](t))
        sym.pprint(s_x)
        sym.pprint(s_y)
        p_x.append(s_x)
        p_y.append(s_y)

    T = 0
    for k in range(n+1):
        dT = (1/2) * m[k] * ( pow(p_x[k].diff(t),2) + pow(p_y[k].diff(t),2) )
        sym.pprint(dT)
        T += dT

    for k in range(n+1):
        S = 0
        for j in range(1,k+1):
            S += q[j](t).diff(t) # theta_i'
        dT = (1/2) * I[k] * pow(S,2)
        sym.pprint(dT)
        T += dT

    V = 0
    for k in range(n+1):
        dV = 9.81 * m[k] * p_y[k]
        sym.pprint(dV)
        V += dV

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

    r = EL(L,q)

    r[0] += sym.Symbol('u[k]')

    q_ = []
    dq_ = []
    ddq_ = []
    for j in range(n+1):
        q_.append(sym.Symbol('q_'+str(j)+'[k]'))
        dq_.append(sym.Symbol('(q_'+str(j)+'[k+1]-q_'+str(j)+'[k])/h'))
        ddq_.append(sym.Symbol('(2*q_'+str(j)+'[k] - q_'+str(j)+'[k-1]-q_'+str(j)+'[k+1])/pow(h,2)'))

    for j in range(n+1):
        for k in range(n+1):
            r[j] = r[j].subs(sym.Derivative(q[k](t),(t,2)),ddq_[k])
            r[j] = r[j].subs(sym.Derivative(q[k](t),(t,1)),dq_[k])
            r[j] = r[j].subs(q[k](t),q_[k])

    f = open(str(n)+'_link_model.txt',"a")
    for k in range(len(r)):
        f.write('r_'+str(k)+' = ')
        f.write(str(r[k]))
        f.write('\n'*2)
    f.close()

for n in range(1,3+1):
    print_model(n)