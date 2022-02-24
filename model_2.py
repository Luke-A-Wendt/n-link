import sympy as sym

'''
model_1 used relative angles between linkages.  This resulted in trig functions
composed of sums of relative angles, which made the EOM larger than necessary.

changes
    • added constraints
        • x[k] = x[k-1] + a[k] * cos(theta[k]) 
        • y[k] = y[k-1] + a[k] * sin(theta[k])
        • x[0] = 0
        • theta[0] = 0
    • new EOM with lagrange multipliers alpha[k] and beta[k]
'''

n = 6

m = []
I = []
a = []

for k in range(n+1):
    m.append(sym.Symbol('m['+str(k)+']'))
    if k ==0 :
        a.append(0)
        I.append(0)
    else:
        a.append(sym.Symbol('a['+str(k)+']'))
        I.append(sym.Symbol('I['+str(k)+']'))

t = sym.Symbol('t')

zero = sym.symbols('0',cls=sym.Function)
zero = 0*zero(t)

x = []
y = []
theta = []
alpha = []
beta = []
for k in range(n+1):
    x.append(sym.symbols('x['+str(k)+']',cls=sym.Function)(t))
    if k == 0:
        y.append(zero)
        theta.append(zero)
        alpha.append(zero)
        beta.append(zero)
    else:
        y.append(sym.symbols('y['+str(k)+']',cls=sym.Function)(t))
        theta.append(sym.symbols('theta['+str(k)+']',cls=sym.Function)(t))
        alpha.append(sym.symbols('alpha['+str(k)+']',cls=sym.Function)(t))
        beta.append(sym.symbols('beta['+str(k)+']',cls=sym.Function)(t))

T = (m[0]/2)*x[0].diff(t)**2
for k in range(1,n+1):
    T+= (m[k]/2)*x[k].diff(t)**2
    T+= (m[k]/2)*y[k].diff(t)**2
    T+= (I[k]/2)*theta[k].diff(t)**2

V = 0
for k in range(1,n+1):
    V+= 9.81*m[k]*y[k]

L = T-V

c_alpha = []
c_beta = []
for k in range(n+1):
    if k == 0:
        c_alpha.append(zero)
        c_beta.append(zero)
    else:
        c_alpha.append(x[k-1]-x[k]+a[k]*sym.cos(theta[k]))
        c_beta.append(y[k-1]-y[k]+a[k]*sym.sin(theta[k]))

c = 0
for k in range(n+1):
    c += alpha[k]*c_alpha[k]
    c += beta[k]*c_beta[k]

L = L + c

def sub_q(L,n):

    q_lookup = []
    j = 0
    for k in range(n+1):
        q_lookup.append((sym.symbols('x['+str(k)+']',cls=sym.Function)(t),sym.symbols('q['+str(j)+']',cls=sym.Function)(t)))
        j+=1
        if k > 0:
            q_lookup.append((sym.symbols('y['+str(k)+']',cls=sym.Function)(t),sym.symbols('q['+str(j)+']',cls=sym.Function)(t)))
            j+=1
            q_lookup.append((sym.symbols('theta['+str(k)+']',cls=sym.Function)(t),sym.symbols('q['+str(j)+']',cls=sym.Function)(t)))
            j+=1

    q = []
    for var in q_lookup:
        L = L.subs(var[0].diff(t),var[1].diff(t))
        L = L.subs(var[0],var[1])
        q.append(var[1])

    return L,q

L,q = sub_q(L,n)

# compute EL
def EL(L,q):# e.g., q_k = x(t)
    r = []
    for k in range(len(q)):
        r_ = L.diff(q[k])-(L.diff(q[k].diff(t))).diff(t)
        r.append(r_)
    return r

r = EL(L,q)
r[0] += sym.Symbol('u[k]')

def qstr(eqn,q,alpha,beta):
    for k in range(len(q)):
        eqn = eqn.subs(sym.Derivative(q[k],(t,2)),sym.Symbol('ddq['+str(k)+']'))
        eqn = eqn.subs(sym.Derivative(q[k],(t,1)),sym.Symbol('dq['+str(k)+']'))
        eqn = eqn.subs(q[k],sym.Symbol('q['+str(k)+'][k]'))
    for k in range(len(alpha)):
        eqn = eqn.subs(sym.Derivative(alpha[k],(t,2)),sym.Symbol('ddalpha['+str(k)+']'))
        eqn = eqn.subs(sym.Derivative(alpha[k],(t,1)),sym.Symbol('dalpha['+str(k)+']'))
        eqn = eqn.subs(alpha[k],sym.Symbol('alpha['+str(k)+'][k]'))
    for k in range(len(beta)):
        eqn = eqn.subs(sym.Derivative(beta[k],(t,2)),sym.Symbol('ddbeta['+str(k)+']'))
        eqn = eqn.subs(sym.Derivative(beta[k],(t,1)),sym.Symbol('dbeta['+str(k)+']'))
        eqn = eqn.subs(beta[k],sym.Symbol('beta['+str(k)+'][k]'))
    eqn = eqn.subs(1.0,1)
    eqn = str(eqn)
    eqn = eqn.replace('(t)','')
    eqn = eqn.replace('cos','casadi.cos')
    eqn = eqn.replace('sin','casadi.sin')
    return eqn

# print
f = open('model.txt','a')
from datetime import datetime
date = datetime.now().strftime("%m-%d-%y %I:%M:%S %p CST")
f.write('\n'*2+'n = '+str(n)+' at '+date+'\n')
f.write('-'*80+'\n'*2)
f.write('eqs = [\n')
for c in c_alpha:
    s,_ = sub_q(c,n)
    s = qstr(s,q,alpha,beta)
    if s != '0':
        f.write('\t'+s+',\n')

for c in c_beta:
    s,_ = sub_q(c,n)
    s = qstr(s,q,alpha,beta)
    if s != '0':
        f.write('\t'+s+',\n')

for k in range(len(q)):
    f.write('\t'+qstr(r[k],q,alpha,beta)+',\n')
f.write(']')
f.close()