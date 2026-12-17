// Check `ftm review` output files against the packaged schemas, from TypeScript.
//
//   node contract/check-flight-review.ts review.json [frames.json ...]
//
// Prints one line per file and exits 0 only when every file conforms. The schema is picked
// from each file's "schema" field. A file whose schema field is unknown is an error.
import { readFileSync } from "node:fs";
import { isFlightReview, isReplayDocument, schemaErrors, type FlightReview, type ReplayDocument } from "./flight-review.ts";

const SCHEMA_DIR = new URL("../src/flight_time_machine/review/schema/", import.meta.url);
const SCHEMAS: Record<string, string> = {
  "ftm.flight_review/1": "flight_review.schema.json",
  "ftm.flight_review.replay/1": "replay.schema.json",
};

function load(path: string | URL): any {
  return JSON.parse(readFileSync(path, "utf-8"));
}

function describe(document: FlightReview | ReplayDocument): string {
  if (document.schema === "ftm.flight_review/1") {
    const review = document as FlightReview;
    return `${review.flight.id}: ${review.verdict}, ${review.findings.length} finding(s)`;
  }
  const replay = document as ReplayDocument;
  return `${replay.flight_id}: ${replay.frame_count} frames every ${replay.step_s} s`;
}

let failed = 0;
const files = process.argv.slice(2);
if (files.length === 0) {
  console.error("usage: node contract/check-flight-review.ts FILE.json [FILE.json ...]");
  process.exit(2);
}
for (const file of files) {
  let document: any;
  try {
    document = load(file);
  } catch (error) {
    console.log(`FAIL ${file}: not readable JSON (${(error as Error).message})`);
    failed += 1;
    continue;
  }
  const name = typeof document?.schema === "string" ? SCHEMAS[document.schema] : undefined;
  if (!name) {
    console.log(`FAIL ${file}: unknown schema ${JSON.stringify(document?.schema)}`);
    failed += 1;
    continue;
  }
  const schema = load(new URL(name, SCHEMA_DIR));
  const ok = document.schema === "ftm.flight_review/1" ? isFlightReview(document, schema) : isReplayDocument(document, schema);
  if (ok) {
    console.log(`OK   ${file}: ${describe(document)}`);
  } else {
    const errors = schemaErrors(document, schema);
    console.log(`FAIL ${file}: ${errors.slice(0, 5).join("; ")}${errors.length > 5 ? ` (and ${errors.length - 5} more)` : ""}`);
    failed += 1;
  }
}
process.exit(failed ? 1 : 0);
