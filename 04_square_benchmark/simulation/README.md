# Monte Carlo simulation of the rectangle benchmark (5 CW + 5 CCW)

**Everything in this folder is simulated, not measured.** Every row of `monte_carlo_trials.csv` carries
`data_source = monte_carlo_simulation` and the random seed, and the real trials in `../data/` are never mixed in.

Run `python3 monte_carlo_trials.py` to regenerate the CSV and figure. Results are reproducible with seed 20261201.

## Model of one simulated trial

* **Physical closure.** Drawn on the sheet (right +, up +) from a normal distribution:
  * mean = the typical error level observed for this robot:
    * clockwise: Δx = −25 mm, Δy = −16 mm, Δθ = −17°
    * anticlockwise: Δx = −5 mm, Δy = −6 mm, Δθ = +3°
  * standard deviation: 3 mm in x and y, 1.5° in heading.

  It is then converted to the start frame (CCW: x = sheet Δx, y = sheet Δy; CW: x = sheet Δy, y = −sheet Δx).
* **Odometry closure.** Drawn from a normal distribution whose mean and standard deviation are taken from the
  odometry end poses the robot really logged (CCW trials 1–4, CW trials 1, 2, 4).
* **Residual.** e = physical closure − odometry closure, the Exercise 4 convention.

![Monte Carlo simulation](monte_carlo_trials.png)
