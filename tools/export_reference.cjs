// SPDX-License-Identifier: MIT
// Optional provenance tool. Run only on a trusted local copy of the reference JavaScript snapshot.
// The committed fixtures allow CTest to run without Node or that snapshot.
'use strict';
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');
const crypto = require('node:crypto');

if (process.argv.length !== 3) throw Error('Usage: node tools/export_reference.cjs SNAPSHOT_ROOT');
const root = path.resolve(process.argv[2], 'assets/js');
const files = ['bras/analysis', 'bras/mechanics', 'bras/robots', 'planification/planning',
               'planification/motion', 'planification/neo'];
const sources = files.map(file => fs.readFileSync(path.join(root, file + '.js'), 'utf8')
  .replaceAll('\r\n', '\n'));
const digest = crypto.createHash('sha256').update(sources.join('\n')).digest('hex');
const rows = [];
const models = {panda: 'Franka Emika Panda', ur5e: 'UR5e', iiwa14: 'KUKA LBR iiwa 14 R820',
                axis09: 'Axis 09'};

function record() {
  const pad = values => [...values, ...Array(9-values.length).fill(0)];
  for (const [id, name] of Object.entries(models)) {
    const world = armWorld(name);
    const target = {point: translation(world.tip(world.goal)), rotation: orientation(world.tip(world.goal))};
    const origin = world.balls[0].center[1];
    let q = world.start;
    for (let i=0; i<=250; ++i) {
      const dt = .01;
      const next = world.balls.map(b => ({...b, center: b.center.slice()}));
      next[0].center[1] = origin - .06*world.size*Math.sin(1.7*((i+1)*dt));
      const candidate = reactiveStep(world, q, target, next, dt);
      const r = world.report;
      if (!candidate) throw Error(id + ' at step ' + i + ': ' + r.reason);
      if ([0, 9, 21, 33, 40, 65, 110, 250].includes(i)) {
        const sample = [i, ...pad(q), ...pad(r.speed), ...pad(r.gradient), ...r.slack,
          yoshikawa6(spatialColumns(forward(name,q))), world.clearance(q), r.active.length];
        if (!sample.every(Number.isFinite)) throw Error('Non-finite reference');
        rows.push([id, ...sample].join(','));
      }
      world.balls[0].center[1] = next[0].center[1];
      q = candidate;
    }
  }
}

vm.runInNewContext(sources.join('\n') + '\n(' + record.toString() + ')()', {performance, models, rows});
const columns = (name, count) => Array.from({length: count}, (_, i) => name + (i+1));
const header = ['robot', 'step', ...columns('q',9), ...columns('dq',9), ...columns('grad',9),
                ...columns('slack',6), 'manipulability', 'clearance', 'active_count'];
const folder = path.resolve(__dirname, '../tests/data');
fs.mkdirSync(folder, {recursive:true});
fs.writeFileSync(path.join(folder, 'simulator.csv'), [header.join(','), ...rows, ''].join('\n'));
fs.writeFileSync(path.join(folder, 'simulator.sha256'), digest+'\n');
console.log(rows.length+' simulator cases from SHA-256 '+digest);
