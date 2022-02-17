# references

- single pendulum
    - [paper](single_pendulum.pdf)
    - [video](https://youtu.be/kO8XzqTLU9Q)
- triple pendulum
    - [paper](triple_pendulum.pdf)
    - [video](https://youtu.be/cyN-CRNrb3E)

# n-link model derivation

![n-link](note.jpg)

# simulation

n-link pendulum on a cart:
- Starting in the downward position, energy is pumped into the pendulum
until it becomes upright.
- The horizontal position and velocities are returned to zero  
- The simulation bounds are
    - |x| ≤ 0.3
    - |ẋ| ≤ 1.3
    - |ẍ| ≤ 22.0

## n = 1

![fig](1/sim.png)
![fig](1/sim.gif)

## n = 2

![fig](2/sim.png)
![fig](2/sim.gif)

## n = 3

![fig](3/sim.png)
![fig](3/sim.gif)

## n = 4

![fig](4/sim.png)
![fig](4/sim.gif)