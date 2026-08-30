# Mathematics

## Two-Link Planar Manipulator

Consider a planar serial manipulator with link lengths `L1` and `L2` and joint angles `theta1` and `theta2`.

### Forward kinematics

The elbow position is

```text
x1 = L1 cos(theta1)
y1 = L1 sin(theta1)
```

The end-effector position is

```text
x = L1 cos(theta1) + L2 cos(theta1 + theta2)
y = L1 sin(theta1) + L2 sin(theta1 + theta2)
```

### Inverse kinematics

For a desired target `(x, y)`, define

```text
r^2 = x^2 + y^2
```

Using the law of cosines,

```text
cos(theta2) = (r^2 - L1^2 - L2^2) / (2 L1 L2)
```

Two analytical solutions normally exist:

```text
theta2 = +acos(cos(theta2))   elbow-up
theta2 = -acos(cos(theta2))   elbow-down
```

For either value of `theta2`,

```text
k1 = L1 + L2 cos(theta2)
k2 = L2 sin(theta2)

theta1 = atan2(y, x) - atan2(k2, k1)
```

### Reachability

The target radius is

```text
r = sqrt(x^2 + y^2)
```

A target is reachable when

```text
|L1 - L2| <= r <= L1 + L2
```

The reachable workspace is therefore an annulus. It becomes a full disk when both links have equal length.
