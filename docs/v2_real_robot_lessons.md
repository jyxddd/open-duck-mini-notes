# Home-made v2 duck: lessons from the real robot (falls, always turning to one side)

As of 2026-12-27. Continues the [simulation training summary](v2_sim_training_summary.md): what went wrong after assembly, on the real robot, and what fixed it.

The home-made v2 is our own biped duck design (not the Open Duck Mini v2). There was no ready-made model for it, so simulation, training and real tests all started from zero. 1.45 kg, 11 servos: Feetech STS3215, with STS3046 at both knees. Controlled by a Raspberry Pi Zero 2W. Training: MuJoCo / mjlab + rsl_rl (PPO) on one RTX 4060 laptop GPU.

**Where it stands:** from the evening of 12-26 to noon on 12-27, 28 straight walks (4 to 6 s each) in the normal setup without a fall. After the zero position was corrected, three 6 s straight walks ended only 6 to 8 degrees off, and 90 degree turns to both sides came out at 79 to 90 degrees.

**In one sentence:** the two biggest problems, falling forward early on and always turning left later, had the same kind of main cause: **servo zero positions that were not set accurately**. No amount of training makes up for a wrong zero.

## 1. Falls

| Date | What happened | Cause | Fix |
|---|---|---|---|
| 12-20 | Fell forward after 0.6 s of walking | The hand-set zeros were wrong: knee 34 degrees off, ankle 31. The two errors cancel, so the trunk looks level and the IMU shows nothing, but the centre of mass sat 24 to 32 mm too far forward | Measured from a side photo and corrected. With the same error, the simulation fell 6 times out of 6; without it, never |
| 12-22 | Models trained to walk straight away never worked on the real robot | No basics before walking | New order: stand, resist pushes, step on the spot, walk, walk and stop, turn |
| 12-24 | First walk without a fall, but the body swayed 2 to 4 times as much as in simulation | Springy hips, a slippery floor and the battery voltage dropping while walking were all missing from the simulation | Added all three to the training as random conditions |
| 12-25 | A hip bracket broke during a right turn: it broke first, then the duck fell | The layer lines ran right across the loaded spot, with only 25 % infill | Thicker redesign, printed lying down, solid |
| 12-26 morning | 5 falls in 10 walks, all forward | In motion the duck is more front-heavy than in simulation (inferred, not measured directly) | Trained with the centre of mass 2 mm further forward; removed the old head and one head servo. No more forward falls in normal walking since |
| 12-26 evening | Walked well, then fell backward as soon as it stopped | The body was still swinging back when it stopped | The head leans forward just before the stop, and a steadier standing model takes over. In simulation 8 falls out of 8 became 0; the real robot stays up too |
| 12-27 morning | A new standing model shook, crept forward and fell after about 10 s | The model reacted 4 to 5 times as strongly as the old one and shook itself up | A "size of reaction" check before any model goes on the robot |

## 2. Always turning left

**How bad it was:** 69 to 86 degrees to the left in a 4 s straight walk, once 101 degrees in 3 s. Told to turn right, it sometimes still turned left.

**Checked, and not the main cause:**

| Suspect | How it was ruled out |
|---|---|
| Dust on the soles | Cleaned and walked again: 86 became 84 degrees |
| Left and right weigh differently | With the measured weights in simulation it pulls to the right instead |
| A 1 mm gap at the right hip | Turns the other way in simulation |
| Slippery floor | It does matter, and foam tape on the soles helped. But on the grippy back of a yoga mat the faults were the same |

**What worked, most effective first:**

1. **The left ankle zero was about 2 degrees off (main cause).** Standing still, the two soles differed by 1.8 degrees in all 20 recordings. Changing only this zero took the same model, on the same day, from 34 to 50 degrees left (6 walks) to 6 to 8 degrees either way (3 walks).
2. **The heading was computed wrongly.** Summing one gyro axis reads too low when the body leans: the program reported 12 degrees where the video showed 65. Heading correction only helped once the whole orientation was used.
3. **The model does not know it has drifted.** Its inputs contain no heading. A gyro loop outside the model now adjusts the turn command all the time.
4. **The model itself was not left-right symmetric.** Every checkpoint had its own fixed drift. Training it as an exactly symmetric model removed that.

**Tried without success:** starting each walk with a fixed correction (it pulls the wrong way on another floor); steering directly with the hip servos (excellent in simulation, fell after 4 s for real).

## 3. Lessons

1. **Check the zero positions first, and more than once.** On 12-24 three recordings seemed to rule out the ankle zero (less than 1 degree of difference). On 12-27 twenty recordings gave 1.8 degrees. That mistake cost more than two days.
2. **A simulation must reproduce the real fault before it is used to choose models.** Not falling in simulation does not mean not falling for real.
3. **What a person sees beats a single number.** "It always turns at the same point", "it is not the floor", "the weight is a bit forward" and "it broke first, then fell" all turned out to be right.
4. **Judge by exams under real conditions, not by the training score.** Several times the score rose while the results got worse.
5. **One walk proves nothing.** Walks differ a lot; take at least three.
6. **Change one thing at a time**, or you cannot tell what helped.

## 4. Still open

- It leans back about 1.4 s after the start, 6 to 26 degrees on the real robot. A softer start cuts the worst case from 25 to 17 degrees in simulation; not yet tried for real.
- Pushed backward while standing, it falls easily: the centre of mass is only 28 mm in front of the heel but 49 mm behind the toe. Being trained now.
- A 4 s walk can still end up to 23 degrees off.
- Told to step on the spot it walks forward; walking backward and side steps are not trained yet.
- Getting up after a fall has not worked on the real robot yet.

## 5. For the next version

1. Give every joint a mechanical reference (locating pin or alignment mark), so the zero is right as assembled, not set by hand or from photos.
2. Stand for 10 s at every start, compare the two soles automatically and warn above 1 degree of difference.
3. Never let layer lines run across a loaded spot; print key parts solid.
4. Add a bearing on the far side of each hip joint to reduce the springiness.
5. Keep the centre of mass over the middle of the foot, with about the same margin in front and behind.
