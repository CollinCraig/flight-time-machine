// Types and a runtime checker for the documents `ftm review` writes.
//
// The JSON Schemas in src/flight_time_machine/review/schema/ are the single source of truth.
// The interfaces below mirror them for TypeScript readers, one property per line, and a Python
// test fails when the two drift apart. `schemaErrors` checks a document against a schema with
// the same keyword subset as the Python validator (review/contract.py) and refuses any other
// keyword, so neither side passes a document the other would reject.
//
// Plain erasable TypeScript only (no enums, no namespaces): Node 22.18 and later run this file
// directly, with no compiler and no packages.

export type SensorId = string; // the sensor ID the log gives, as a decimal string: "0", "1", "2"

export type CheckStatus = "drift" | "no_drift" | "insufficient_evidence" | "unsupported";
export type PairStatus = "drift" | "no_drift" | "insufficient_evidence";
export type Verdict = "DRIFT" | "CLEAR" | "INSUFFICIENT" | "UNSUPPORTED";
export type FrameState = "no_check" | "outside" | "baseline" | "nominal" | "watch" | "drift";

export interface Flight {
  id: string;
  file: string;
  autopilot: "ardupilot" | "px4";
  firmware: string;
  duration_s: number;
  t_arm: number | null;
  t_disarm: number | null;
  sha256: string | null;
  bytes: number | null;
}

export interface AnalysisWindow {
  t_start: number;
  t_end: number;
  source: "armed" | "whole_log";
  calibration_t: number | null;
}

export interface BaroInstance {
  samples: number;
  rate_hz: number;
  t_first: number;
  t_last: number;
  finite_alt_samples: number;
  unhealthy_samples: number;
}

export interface BaroSensors {
  instances: Record<SensorId, BaroInstance>;
  reference: SensorId | null;
  reference_source: "BARO_PRIMARY" | "lowest_id" | "only_sensor" | null;
}

export interface Pair {
  reference: SensorId;
  instance: SensorId;
  status: PairStatus;
  reason: string;
  samples: number;
  baseline_offset_m: number | null;
  noise_sd_m: number | null;
  threshold_m: number | null;
  peak_shift_m: number | null;
  final_shift_m: number | null;
  detected_t: number | null;
  onset_t: number | null;
  onset_after_arm_s: number | null;
  ramp_end_t: number | null;
  ramp_rate_m_s: number | null;
  shape: "ramp" | "step" | null;
  persistent: boolean | null;
}

export interface Attribution {
  method: "gps_altitude" | "none";
  instance: SensorId | null;
  changes_m: Record<SensorId, number | null>;
  reason: string;
}

export interface Check {
  id: "baro_divergence";
  status: CheckStatus;
  summary: string;
  pairs: Pair[];
  drifting_instance: SensorId | null;
  attribution: Attribution | null;
}

export interface Finding {
  id: string;
  check: "baro_divergence";
  severity: "warning";
  sensor: "baro";
  instance: SensorId | null;
  pair: [SensorId, SensorId];
  t: number;
  t_after_arm_s: number | null;
  text: string;
  evidence: string;
}

export interface FlightEvent {
  t: number;
  kind: string;
  detail: string;
  code: number | null;
}

export interface Options {
  baseline_s: number;
  smooth_s: number;
  min_shift_m: number;
  k_sigma: number;
  hold_s: number;
  settle_s: number;
  min_window_s: number;
  max_ramp_s: number;
  fit_step_s: number;
  min_gps_samples: number;
  gps_window_s: number;
}

export interface FlightReview {
  schema: "ftm.flight_review/1";
  version: string;
  flight: Flight;
  window: AnalysisWindow | null;
  sensors: { baro: BaroSensors };
  checks: Check[];
  findings: Finding[];
  events: FlightEvent[];
  verdict: Verdict;
  options: Options;
  notes: string[];
  damage: string[];
}

export interface Frame {
  t: number;
  t_since_arm: number | null;
  armed: boolean;
  mode: string;
  baro_alt_m: Record<SensorId, number | null>;
  baro_diff_m: Record<SensorId, number | null>;
  excursion_m: Record<SensorId, number | null>;
  state: FrameState;
  events: FlightEvent[];
  findings: string[];
}

export interface ReplayDocument {
  schema: "ftm.flight_review.replay/1";
  version: string;
  flight_id: string;
  step_s: number;
  t_start: number;
  t_end: number;
  frame_count: number;
  frames: Frame[];
}

// ---- runtime checker ---------------------------------------------------------------------------

type Json = null | boolean | number | string | Json[] | { [key: string]: Json };
type Schema = { [key: string]: any };

const ANNOTATIONS = new Set(["$schema", "$id", "title", "description", "$defs"]);
const KEYWORDS = new Set(["type", "const", "enum", "properties", "required", "additionalProperties",
  "propertyNames", "items", "minItems", "maxItems", "minimum", "exclusiveMinimum", "pattern", "oneOf", "$ref"]);

function typeOk(value: unknown, name: string): boolean {
  switch (name) {
    case "null": return value === null;
    case "boolean": return typeof value === "boolean";
    case "integer": return typeof value === "number" && Number.isInteger(value);
    case "number": return typeof value === "number" && Number.isFinite(value);
    case "string": return typeof value === "string";
    case "array": return Array.isArray(value);
    case "object": return typeof value === "object" && value !== null && !Array.isArray(value);
    default: throw new Error(`schema uses an unsupported type ${JSON.stringify(name)}`);
  }
}

function sameJson(a: unknown, b: unknown): boolean {
  return JSON.stringify(a) === JSON.stringify(b);
}

function resolve(root: Schema, ref: string): Schema {
  if (!ref.startsWith("#/")) throw new Error(`schema reference ${ref} is not local`);
  let node: any = root;
  for (const part of ref.slice(2).split("/")) node = node[part];
  return node as Schema;
}

function check(value: unknown, schema: Schema, root: Schema, path: string, errors: string[]): void {
  for (const key of Object.keys(schema)) {
    if (!KEYWORDS.has(key) && !ANNOTATIONS.has(key)) {
      throw new Error(`schema at ${path} uses a keyword this checker does not check: ${key}`);
    }
  }
  if ("$ref" in schema) check(value, resolve(root, schema.$ref), root, path, errors);
  if ("type" in schema) {
    const names: string[] = Array.isArray(schema.type) ? schema.type : [schema.type];
    if (!names.some((name) => typeOk(value, name))) {
      errors.push(`${path}: expected ${names.join(" or ")}, got ${value === null ? "null" : typeof value}`);
      return;
    }
  }
  if ("const" in schema && !sameJson(value, schema.const)) {
    errors.push(`${path}: expected ${JSON.stringify(schema.const)}, got ${JSON.stringify(value)}`);
  }
  if ("enum" in schema && !schema.enum.some((option: unknown) => sameJson(value, option))) {
    errors.push(`${path}: ${JSON.stringify(value)} is not one of ${JSON.stringify(schema.enum)}`);
  }
  if ("oneOf" in schema) {
    let matches = 0;
    for (const option of schema.oneOf) {
      const trial: string[] = [];
      check(value, option, root, path, trial);
      if (trial.length === 0) matches += 1;
    }
    if (matches !== 1) errors.push(`${path}: matches ${matches} of the allowed shapes, expected exactly one`);
  }
  if (typeof value === "number") {
    if ("minimum" in schema && value < schema.minimum) errors.push(`${path}: ${value} is below the minimum ${schema.minimum}`);
    if ("exclusiveMinimum" in schema && value <= schema.exclusiveMinimum) {
      errors.push(`${path}: ${value} must be above ${schema.exclusiveMinimum}`);
    }
  }
  if (typeof value === "string" && "pattern" in schema && !new RegExp(schema.pattern).test(value)) {
    errors.push(`${path}: ${JSON.stringify(value)} does not match ${schema.pattern}`);
  }
  if (Array.isArray(value)) {
    if ("minItems" in schema && value.length < schema.minItems) errors.push(`${path}: ${value.length} items, at least ${schema.minItems} needed`);
    if ("maxItems" in schema && value.length > schema.maxItems) errors.push(`${path}: ${value.length} items, at most ${schema.maxItems} allowed`);
    if ("items" in schema) value.forEach((item, i) => check(item, schema.items, root, `${path}[${i}]`, errors));
  }
  if (typeOk(value, "object")) {
    const object = value as { [key: string]: unknown };
    for (const key of schema.required ?? []) {
      if (!(key in object)) errors.push(`${path}: missing required key ${JSON.stringify(key)}`);
    }
    const properties: Schema = schema.properties ?? {};
    const extra = "additionalProperties" in schema ? schema.additionalProperties : true;
    for (const [key, item] of Object.entries(object)) {
      if ("propertyNames" in schema) check(key, schema.propertyNames, root, `${path} key ${JSON.stringify(key)}`, errors);
      if (key in properties) check(item, properties[key], root, `${path}.${key}`, errors);
      else if (extra === false) errors.push(`${path}: unexpected key ${JSON.stringify(key)}`);
      else if (typeof extra === "object") check(item, extra, root, `${path}.${key}`, errors);
    }
  }
}

/** Every way `document` breaks `schema`. An empty list means it conforms. */
export function schemaErrors(document: Json | unknown, schema: Schema): string[] {
  const errors: string[] = [];
  check(document, schema, schema, "$", errors);
  return errors;
}

export function isFlightReview(document: unknown, schema: Schema): document is FlightReview {
  return schemaErrors(document, schema).length === 0;
}

export function isReplayDocument(document: unknown, schema: Schema): document is ReplayDocument {
  return schemaErrors(document, schema).length === 0;
}
