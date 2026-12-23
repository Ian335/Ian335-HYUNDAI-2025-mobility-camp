# Autonomous LEGO SPIKE car

A small car that follows a line, counts intersections, waits for a traffic light, finds a parking bay between two pillars, parks, and drives home. It took **3rd place** at the Hyundai Smart AI Mobility Camp in October 2025.

<img src="images/robot.jpg" width="360" alt="The car, with the HuskyLens camera on top">

| | |
|---|---|
| Line following | proportional control on reflected light |
| Intersections | counted from yellow markings, with a 50 ms check and a cooldown so one marking never counts twice |
| Traffic light | HuskyLens camera; the signal must hold for 80 ms before the car reacts |
| Parking | ultrasonic sensor finds the pillar, then a fixed sequence of four moves |

## Program flow

```mermaid
flowchart LR
    A["Start<br/>ignore red for 1 s"] --> B["First<br/>5 turns"]
    B --> C["Next<br/>5 turns"]
    C --> D["Wait for<br/>green light"]
    D --> E["Find pillar<br/>within 120 mm"]
    E --> F["Park, lights,<br/>pull out"]
    F --> G["Drive to<br/>red line, stop"]
```

## 2.5 times faster with the same steering

The camp's example program drove at 200°/s with a gain of 5. The final version runs at 500°/s with a gain of 2.

The controller turns the light error into a steering command $u = K(R - 50)$. For wheel speed $v$, wheel radius $r$ and track width $b$, the car turns at

```math
\omega = \frac{2\,r\,v}{100\,b}\,K\,(R - 50)
```

So the response to a given error depends on $K v$, not on $K$ alone:

```math
5 \times 200 = 2 \times 500 = 1000
```

Raising the speed 2.5 times and cutting the gain 2.5 times gives the same turning rate for the same error.

The lower gain also helps in another way. The sensor reads about 30% on black and 90% on white. With a gain of 5 the command would run from -100 to +200, but the motors stop at 100, so on bright floor the car loses proportional control. With a gain of 2 it stays between -40 and +80.

![Steering command, and the parking path from above](images/tuning.png)

## The turn settings agree with each other

A 90° spin turns both wheels, and a 90° pivot turns only one:

```math
\theta_\text{spin} = 45\,\frac{b}{r}, \qquad \theta_\text{pivot} = 90\,\frac{b}{r}
```

Each tuned angle therefore gives its own estimate of $b/r$:

| Setting | Wheel angle | $b/r$ |
|---|---|---|
| Camp spin | 205° | 4.56 |
| Camp pivot | 415° | 4.61 |
| My spin | 200° | 4.44 |

The three agree within 4%. My pivot setting, 370°, turns the car only about 82°. The line follower corrects the rest.

## Parking

I extended the example's parking move so the car goes deeper into the bay and then straightens up:

| | Camp example | Final |
|---|---|---|
| Turn in | 44° | 66° |
| Sideways travel | 1.08 track widths | 1.58 track widths |
| Final heading | 0° | 0° |

The exit plays the same wheel angles backwards. In the kinematic model the car returns to its starting pose, with an error of $10^{-15}$. On the real floor, wheel slip decides how close it gets.

Run `python analysis/robot_math.py` to reproduce these numbers.

## What I would change

The parking move runs open loop, so it cannot notice slip. The hub has a gyroscope, and ending each turn on measured heading instead of wheel angle would fix that.

## Credits

LEGO wiring, the robot build and the starting examples came from the camp organizers (HandsOn Technology). The state machine, intersection counting, traffic-light logic and tuning are in `hyundai_mobility_2025_main.py`.
