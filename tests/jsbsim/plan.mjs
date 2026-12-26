// Test path from the web planner's own code: a circuit north, east, south, west with 200 m radius corners, so a
// west wind is a crosswind from the left, a tailwind, a crosswind from the right and a headwind.
import { TrajectoryPlan } from '../../ground_station/web/src/trajectory.js';

const plan = new TrajectoryPlan();
const line = (n0, e0, n1, e1, k) => {
  for (let i = 0; i <= k; i++) plan.add(n0 + ((n1 - n0) * i) / k, e0 + ((e1 - e0) * i) / k);
};
const corner = (nc, ec, from) => {
  for (let a = from + 15; a < from + 90; a += 15) {
    const r = (a * Math.PI) / 180;
    plan.add(nc + 200 * Math.cos(r), ec + 200 * Math.sin(r));
  }
};
line(0, 0, 500, 0, 5);
corner(500, 200, -90);
line(700, 200, 700, 600, 4);
corner(500, 600, 0);
line(500, 800, 0, 800, 5);
corner(0, 600, 90);
line(-200, 600, -200, 200, 4);

const { points } = plan.sample();
console.log(JSON.stringify({ id: 1, points: points.map((p) => [p.x, p.y, p.vx, p.vy, p.at, p.jt, p.t]) }));
