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

n = 2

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
for k in range(n+1):
    x.append(sym.symbols('x['+str(k)+']',cls=sym.Function)(t))
    if k == 0:
        y.append(zero)
        theta.append(zero)
    else:
        y.append(sym.symbols('y['+str(k)+']',cls=sym.Function)(t))
        theta.append(sym.symbols('theta['+str(k)+']',cls=sym.Function)(t))

T = (m[0]/2)*x[0].diff(t)**2
for k in range(1,n+1):
    T+= (m[k]/2)*x[k].diff(t)**2
    T+= (m[k]/2)*y[k].diff(t)**2
    T+= (I[k]/2)*theta[k].diff(t)**2

V = 0
for k in range(1,n+1):
    V+= 9.81*m[k]*y[k]

L = T-V

alpha = sym.symbols('alpha[k]',cls=sym.Function)(t)
beta = sym.symbols('beta[k]',cls=sym.Function)(t)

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
    c += alpha*c_alpha[k]
    c += beta*c_beta[k]

L = L + c

sym.pprint(L)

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

def qstr(eqn,q):
    for k in range(len(q)):
        eqn = eqn.subs(sym.Derivative(q[k],(t,2)),sym.Symbol('ddq['+str(k)+']'))
        eqn = eqn.subs(sym.Derivative(q[k],(t,1)),sym.Symbol('dq['+str(k)+']'))
        eqn = eqn.subs(q[k],sym.Symbol('q['+str(k)+'][k]'))
    eqn = eqn.subs(1.0,1)
    # eqn = eqn.subs(sym.symbols('alpha[k]',cls=sym.Function)(t),sym.Symbol('alpha[k]'))
    # eqn = eqn.subs(sym.symbols('beta[k]',cls=sym.Function)(t),sym.Symbol('beta[k]'))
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
    s = qstr(s,q)
    if s != '0':
        f.write('\t'+s+',\n')

for c in c_beta:
    s,_ = sub_q(c,n)
    s = qstr(s,q)
    if s != '0':
        f.write('\t'+s+',\n')

for k in range(len(q)):
    f.write('\t'+qstr(r[k],q)+',\n')
f.write(']')
f.close()