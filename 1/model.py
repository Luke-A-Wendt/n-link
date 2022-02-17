# ------------------------------------------------------------------------------
import sympy as sym

n = 1

a = []
m = []
I = []
for k in range(n+1):
    m.append(sym.symbols('m_'+str(k)))
    if k > 0:
        a.append(sym.symbols('a_'+str(k)))
        I.append(sym.symbols('I_'+str(k)))
    else:
        a.append(None)
        I.append(None)

t = sym.Symbol('t')

q = []
for k in range(n+1): # q= [x,theta]
    q.append(sym.symbols('q_'+str(k),cls=sym.Function))

p_1_x = q[0](t) + a[1]*sym.cos(q[1](t))
p_1_y = a[1]*sym.sin(q[1](t))

T = (1/2)*m[0]*pow(q[0](t).diff(t),2)\
+ (1/2) * m[1]* ( pow(p_1_x.diff(t),2) + pow(p_1_y.diff(t),2) )\
+ I[1] * pow(q[1](t).diff(t),2)

V = 9.81 * m[1] * p_1_y

L = sym.simplify(T - V)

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

print(r)

q_0, dq_0, ddq_0, q_1, dq_1, ddq_1 =\
sym.symbols('q_0, dq_0, ddq_0, q_1, dq_1, ddq_1')

q = []
dq = []
ddq = []
for k in range(1+1):
    q.append(sym.Symbol('q_'+str(k)))
    dq.append(sym.Symbol('dq_'+str(k)))
    ddq.append(sym.Symbol('ddq_'+str(k)))

# r_0 = r_0.subs(sym.Derivative(x(t),(t,2)),ddq_0)
# r_0 = r_0.subs(sym.Derivative(x(t),(t,1)),dq_0)

# r_0 = r_0.subs(theta_1(t),q_1)
# r_0 = r_0.subs(sym.Derivative(theta_1(t),(t,1)),dq_1)
# r_0 = r_0.subs(sym.Derivative(theta_1(t),(t,2)),ddq_1)

# r_1 = r_1.subs(sym.Derivative(x(t),(t,1)),dq_0)
# r_1 = r_1.subs(sym.Derivative(x(t),(t,2)),ddq_0)

# r_1 = r_1.subs(theta_1(t),q_1)
# r_1 = r_1.subs(sym.Derivative(theta_1(t),(t,1)),dq_1)
# r_1 = r_1.subs(sym.Derivative(theta_1(t),(t,2)),ddq_1)