// The web demo must give the same answer as the C++ code.   node tests/test_js.mjs build/latefuse
import { execFileSync } from "node:child_process";
import { mkdtempSync, readFileSync, rmSync, writeFileSync } from "node:fs";
import { tmpdir } from "node:os";
import { join, resolve } from "node:path";
import { parseLog, play, simulate, VARIANTS, withFaults } from "../docs/latefuse.mjs";

const tool = resolve(process.argv[2]);
const dir = mkdtempSync(join(tmpdir(), "latefuse-"));
let failed = 0;
const check = (ok, what) => { console.log(ok ? "ok  " : "FAIL", what); if (!ok) failed++; };
try {
  const file = join(dir, "log.csv");
  execFileSync(tool, ["simulate", "--out", file, "--seed", "5", "--delay", "3", "--wrong", "0.2", "--lost", "0.2"]);
  const log = parseLog(readFileSync(file, "utf8"));
  // Move the start 150 m away, so the restart rule must work too.
  const lost = readFileSync(file, "utf8").replace(/^init,0,([^,]+)/m, (_, x) => `init,0,${Number(x) + 150}`);
  const lostFile = join(dir, "lost.csv");
  writeFileSync(lostFile, lost);
  for (const [name, path, l] of [["bad day", file, log], ["150 m wrong start", lostFile, parseLog(lost)]])
    for (const v of VARIANTS) {
      const cpp = Number(execFileSync(tool, ["run", path, "--filter", v.name, "--out", join(dir, "est.csv")], { encoding: "utf8" }));
      const js = play(l, v).rmse;
      check(Math.abs(cpp - js) < 1e-5 * (1 + cpp), `${name}, ${v.name}: C++ ${cpp.toFixed(6)} m, JS ${js.toFixed(6)} m`);
    }
  const sim = withFaults(simulate(1), { delay: 3, wrong: 0.1, lost: 0.2 }, 80, 1, true);
  const plain = play(sim, VARIANTS[0]).rmse, best = play(sim, VARIANTS.at(-1)).rmse;
  check(best < 0.3 * plain, `demo simulation: plain ${plain.toFixed(2)} m, latefuse ${best.toFixed(2)} m`);
  for (const bad of ["input,1,2", "init,0,0,0,0,1,1,1\nhello,1", "init,0,0,0,0,1,1,1\ninput,0,1,0,x"]) {
    let threw = false;
    try { parseLog(bad); } catch { threw = true; }
    check(threw, "a broken log gives an error, not a wrong answer");
  }
} finally {
  rmSync(dir, { recursive: true });
}
process.exit(failed ? 1 : 0);
