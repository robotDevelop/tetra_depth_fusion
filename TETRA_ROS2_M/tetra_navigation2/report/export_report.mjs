// Offline only: Excel calculation/rendering never runs in the control loop.
import fs from 'node:fs/promises';
import path from 'node:path';
import { Workbook, SpreadsheetFile } from '@oai/artifact-tool';

const [input, output] = process.argv.slice(2);
if (!input || !output) throw new Error('Usage: export_report.mjs report.json comparison.xlsx');
const payload = JSON.parse(await fs.readFile(input, 'utf8'));
const rows = payload.runs;
const columns = [...new Set([
  'run_id', 'scenario', 'local_planner', 'outcome', 'data_kind', 'comparison_eligible',
  'duration_s', 'path_length_m', 'odom_coverage_ratio', 'depth_clearance_min_m',
  'depth_fresh_ratio', 'physical_collision_count', 'motion_valid', 'depth_metric_valid',
  'collision_reviewed', 'collision_trial', 'group_id', 'condition_id', 'config_id',
  'duration_valid', 'duration_squared_s2', 'odom_jumps', ...rows.flatMap(row => Object.keys(row)),
])];
function letter(index) {
  let text = '';
  for (let n = index + 1; n > 0; n = Math.floor((n - 1) / 26)) text = String.fromCharCode(65 + (n - 1) % 26) + text;
  return text;
}
const col = name => letter(columns.indexOf(name));
const last = rows.length + 1;
const ref = name => `'Runs'!$${col(name)}$2:$${col(name)}$${last}`;
const literal = value => typeof value === 'string' && /^[=+@\-\t\r]/.test(value) ? `'${value}` : value;
const wb = Workbook.create();
const summary = wb.worksheets.add('Comparison');
const data = wb.worksheets.add('Runs');
for (const sheet of [summary, data]) sheet.showGridLines = false;
data.getRange(`A1:${letter(columns.length - 1)}${last}`).values = [columns,
  ...rows.map(row => columns.map(key => key.endsWith('_utc') && row[key]
    ? new Date(row[key]) : literal(row[key] ?? null)))];
for (let i = 2; i <= last; i++) {
  const cell = name => `${col(name)}${i}`;
  data.getRange(cell('duration_valid')).formulas = [[`=IF(ISNUMBER(${cell('duration_s')}),1,0)`]];
  data.getRange(cell('duration_squared_s2')).formulas = [[`=IF(ISNUMBER(${cell('duration_s')}),${cell('duration_s')}^2,"")`]];
  data.getRange(cell('motion_valid')).formulas = [[`=IF(AND(ISNUMBER(${cell('path_length_m')}),${cell('odom_coverage_ratio')}>=0.9,${cell('odom_jumps')}=0),1,0)`]];
  data.getRange(cell('depth_metric_valid')).formulas = [[`=IF(AND(ISNUMBER(${cell('depth_clearance_min_m')}),${cell('depth_fresh_ratio')}>=0.9),1,0)`]];
  data.getRange(cell('collision_reviewed')).formulas = [[`=IF(ISNUMBER(${cell('physical_collision_count')}),1,0)`]];
  data.getRange(cell('collision_trial')).formulas = [[`=IF(ISNUMBER(${cell('physical_collision_count')}),IF(${cell('physical_collision_count')}>0,1,0),0)`]];
}
const used = data.getUsedRange();
used.format.font = {name: 'Arial', size: 10, color: '#172B4D'};
used.format.columnWidth = 19;
used.format.rowHeight = 20;
data.getRange(`A1:${letter(columns.length - 1)}1`).format = {
  fill: '#23395B', font: {color: '#FFFFFF', bold: true, name: 'Arial', size: 10},
  wrapText: true, rowHeight: 58, verticalAlignment: 'center', horizontalAlignment: 'center',
};
data.getRange(`A2:${letter(columns.length - 1)}${last}`).setNumberFormat('0.000');
for (const key of columns) {
  if (/(_id|_sha256|plugin|notes|reason|scope|utc|source_run_dir|local_planner|scenario|outcome|data_kind|experiment|session_id)$/.test(key)) {
    data.getRange(`${col(key)}1:${col(key)}${last}`).format.columnWidth = key === 'source_run_dir' ? 65 : 27;
    data.getRange(`${col(key)}2:${col(key)}${last}`).setNumberFormat('@');
  }
  if (/(count|samples|events|updates|recoveries|jumps|gaps|out_of_order)$/.test(key) ||
      ['comparison_eligible', 'motion_valid', 'depth_metric_valid', 'collision_reviewed',
       'collision_trial', 'duration_valid', 'run_number'].includes(key)) {
    data.getRange(`${col(key)}2:${col(key)}${last}`).setNumberFormat('0');
  }
  if (key.endsWith('_utc')) {
    data.getRange(`${col(key)}2:${col(key)}${last}`).setNumberFormat('yyyy-mm-dd hh:mm:ss.000');
    data.getRange(`${col(key)}1:${col(key)}${last}`).format.columnWidth = 29;
  }
}
data.freezePanes.freezeRows(1);
data.freezePanes.freezeColumns(3);
data.tables.add(`A1:${letter(columns.length - 1)}${last}`, true, 'ExperimentRuns');

summary.getRange('A2').values = [['TETRA local planner 실험 비교']];
summary.getRange('A2').format.font = {name: 'Arial', size: 14, bold: true, color: '#172B4D'};
const kinds = [...new Set(rows.map(row => row.data_kind))];
summary.getRange('A3').values = [[kinds.every(kind => kind === 'synthetic')
  ? '검증용 합성 데이터 (실제 주행 성능 아님)' : `데이터 구분: ${kinds.join(', ')}`]];
summary.getRange('A4').values = [['충돌률은 사람이 검토한 실험만 집계합니다. 빈칸은 측정·검토 자료가 없는 항목입니다.']];
summary.getRange('A5').values = [['조건 ID는 지도·공통 설정·시나리오·CPU 측정 범위를 구분합니다. 시간·경로 평균은 성공한 실험 기준입니다.']];
const headers = ['조건 ID', '알고리즘 / 설정', '완료 실험 수', '성공 수', '성공률',
                 '성공 시간 평균 (s)', '성공 시간 SD (s)', '경로 평균 (m)',
                 '평균 최소 depth 여유 (m)', '충돌 검토 수', '충돌 발생률'];
summary.getRange('A7:K7').values = [headers];
const checks = [];
for (let index = 0; index < payload.comparisons.length; index++) {
  const group = payload.comparisons[index];
  const row = index + 8;
  const criteria = `${ref('group_id')},"${group.group_id}",${ref('comparison_eligible')},1`;
  const successes = `${criteria},${ref('outcome')},"succeeded"`;
  const duration = `${successes},${ref('duration_valid')},1`;
  const motion = `${successes},${ref('motion_valid')},1`;
  const depth = `${criteria},${ref('depth_metric_valid')},1`;
  const reviewed = `${criteria},${ref('collision_reviewed')},1`;
  const n = `COUNTIFS(${duration})`;
  const sum = `SUMIFS(${ref('duration_s')},${duration})`;
  const sumSquares = `SUMIFS(${ref('duration_squared_s2')},${duration})`;
  summary.getRange(`A${row}:B${row}`).values = [[group.condition_id, `${group.local_planner} / ${group.config_id.slice(0, 6)}`]];
  summary.getRange(`C${row}:K${row}`).formulas = [[
    `=COUNTIFS(${criteria})`, `=COUNTIFS(${successes})`, `=IF(C${row}>0,D${row}/C${row},"")`,
    `=IF(${n}>0,AVERAGEIFS(${ref('duration_s')},${duration}),"")`,
    `=IF(${n}>1,SQRT(MAX(0,(${sumSquares}-${sum}^2/${n})/(${n}-1))),"")`,
    `=IF(COUNTIFS(${motion})>0,AVERAGEIFS(${ref('path_length_m')},${motion}),"")`,
    `=IF(COUNTIFS(${depth})>0,AVERAGEIFS(${ref('depth_clearance_min_m')},${depth}),"")`,
    `=COUNTIFS(${reviewed})`,
    `=IF(J${row}>0,SUMIFS(${ref('collision_trial')},${reviewed})/J${row},"")`,
  ]];
  checks.push([row, [group.completed_trials, group.successes, group.success_rate,
    group.successful_duration_mean_s, group.successful_duration_sd_s, group.successful_path_mean_m,
    group.mean_min_depth_clearance_m, group.collision_reviewed_trials, group.collision_rate]]);
}
const end = payload.comparisons.length + 7;
summary.getRange(`A3:K${end}`).format.font = {name: 'Arial', size: 10, color: '#172B4D'};
summary.getRange(`A7:K${end}`).format.columnWidth = 18;
summary.getRange(`A7:K${end}`).format.rowHeight = 24;
summary.getRange('B7:B'+end).format.columnWidth = 24;
summary.getRange('A7:K7').format = {fill: '#23395B',
  font: {color: '#FFFFFF', bold: true, name: 'Arial', size: 10},
  wrapText: true, rowHeight: 42, horizontalAlignment: 'center', verticalAlignment: 'center'};
summary.getRange(`C8:D${end}`).setNumberFormat('0');
summary.getRange(`E8:E${end}`).setNumberFormat('0.0%');
summary.getRange(`F8:I${end}`).setNumberFormat('0.000');
summary.getRange(`J8:J${end}`).setNumberFormat('0');
summary.getRange(`K8:K${end}`).setNumberFormat('0.0%');
summary.getRange(`A${end+3}`).values = [[`생성: ${payload.generated_utc}  |  원본: ${payload.source_root}`]];
summary.getRange(`A${end+4}`).values = [['새 로그나 충돌 판정을 추가한 뒤 export 명령을 다시 실행하세요. 원본 CSV·JSON은 변경하지 않습니다.']];
wb.recalculate();
for (const [row, expected] of checks) {
  const actual = summary.getRange(`C${row}:K${row}`).values[0];
  for (let i = 0; i < expected.length; i++) {
    if (expected[i] == null && (actual[i] == null || actual[i] === '')) continue;
    if (typeof actual[i] !== 'number' || Math.abs(actual[i] - expected[i]) > 1e-7) {
      throw new Error(`Excel/Python mismatch at row ${row}, column ${i+3}: ${actual[i]} vs ${expected[i]}`);
    }
  }
}
// Verify that derived comparison cells respond to changes, then restore inputs.
const durationIndex = rows.findIndex(row => row.comparison_eligible && row.outcome === 'succeeded' && typeof row.duration_s === 'number');
if (durationIndex >= 0) {
  const original = rows[durationIndex];
  const groupIndex = payload.comparisons.findIndex(group => group.group_id === original.group_id);
  const group = payload.comparisons[groupIndex];
  const inputCell = data.getRange(`${col('duration_s')}${durationIndex + 2}`);
  inputCell.values = [[original.duration_s + 1]];
  wb.recalculate();
  const expected = group.successful_duration_mean_s + 1 / group.successful_duration_n;
  if (Math.abs(summary.getRange(`F${groupIndex + 8}`).values[0][0] - expected) > 1e-7) {
    throw new Error('Duration input recalculation failed');
  }
  inputCell.values = [[original.duration_s]];
}
const labelIndex = rows.findIndex(row => row.comparison_eligible && row.collision_reviewed);
if (labelIndex >= 0) {
  const original = rows[labelIndex];
  const groupIndex = payload.comparisons.findIndex(group => group.group_id === original.group_id);
  const group = payload.comparisons[groupIndex];
  const inputCell = data.getRange(`${col('physical_collision_count')}${labelIndex + 2}`);
  inputCell.values = [[null]];
  wb.recalculate();
  if (summary.getRange(`J${groupIndex + 8}`).values[0][0] !== group.collision_reviewed_trials - 1) {
    throw new Error('Missing collision label was incorrectly counted as reviewed');
  }
  inputCell.values = [[original.physical_collision_count]];
}
wb.recalculate();
console.log((await wb.inspect({kind: 'table', range: `Comparison!A7:K${end}`, include: 'values,formulas', tableMaxRows: 8, tableMaxCols: 11, maxChars: 2500})).ndjson);
const errors = await wb.inspect({kind: 'match', searchTerm: '#REF!|#DIV/0!|#VALUE!|#NAME\\?|#N/A|#NUM!|#NULL!', options: {useRegex: true, maxResults: 10}, maxChars: 1200});
console.log(errors.ndjson);
const directory = path.dirname(output);
await fs.mkdir(directory, {recursive: true});
for (const [sheetName, range, file] of [
  ['Comparison', `A1:K${Math.min(end+4, 25)}`, 'comparison_preview.png'],
  ['Runs', `A1:L${Math.min(last, 8)}`, 'runs_preview.png'],
]) {
  const preview = await wb.render({sheetName, range, scale: 1, format: 'png'});
  await fs.writeFile(path.join(directory, file), new Uint8Array(await preview.arrayBuffer()));
}
const xlsx = await SpreadsheetFile.exportXlsx(wb);
await xlsx.save(output);
console.log(`Excel saved: ${output}`);
