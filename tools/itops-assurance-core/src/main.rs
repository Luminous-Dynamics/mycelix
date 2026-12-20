use itops_assurance_core::{
    agentops::{evaluate_attribution, oracle_smoke_submission, AttributionSubmission, OracleCorpus, TraceCorpus},
    campaign::{score_campaign, Campaign},
    fence::{check_interleavings, check_unknown_ack_retry_barrier},
    harness::{validate_harness, HarnessCorpus},
    prefix::{evaluate_prefix, oracle_smoke_submission as prefix_oracle_submission, PrefixCorpus, PrefixOracleCorpus, PrefixSubmission},
    read_json, write_json,
};
use std::{env, path::PathBuf, process::ExitCode};

fn usage() -> &'static str {
    "Usage:\n  itops-assure fence-model [output.json]\n  itops-assure evaluate-agentops <inputs.json> <oracle.json> <submission.json|oracle-smoke> [output.json]\n  itops-assure evaluate-prefix <inputs.json> <oracle.json> <submission.json|oracle-smoke> [output.json]\n  itops-assure score-campaign <campaign.json> [output.json]\n  itops-assure validate-harness <corpus.json> [output.json]"
}

fn output<T: serde::Serialize>(value: &T, path: Option<PathBuf>) -> Result<(), String> {
    if let Some(path) = path {
        write_json(path, value)
    } else {
        println!("{}", serde_json::to_string_pretty(value).map_err(|e| e.to_string())?);
        Ok(())
    }
}

fn run() -> Result<(), String> {
    let mut args = env::args().skip(1);
    let command = args.next().ok_or_else(|| usage().to_string())?;
    match command.as_str() {
        "fence-model" => {
            let path = args.next().map(PathBuf::from);
            if args.next().is_some() { return Err(usage().into()); }
            let report = serde_json::json!({
                "interleavings": check_interleavings()?,
                "unknown_ack_retry_barrier": check_unknown_ack_retry_barrier(),
            });
            output(&report, path)
        }
        "evaluate-agentops" => {
            let input_path = args.next().ok_or_else(|| usage().to_string())?;
            let oracle_path = args.next().ok_or_else(|| usage().to_string())?;
            let submission_arg = args.next().ok_or_else(|| usage().to_string())?;
            let output_path = args.next().map(PathBuf::from);
            if args.next().is_some() { return Err(usage().into()); }
            let inputs: TraceCorpus = read_json(input_path)?;
            let oracle: OracleCorpus = read_json(oracle_path)?;
            let submission: AttributionSubmission = if submission_arg == "oracle-smoke" {
                oracle_smoke_submission(&oracle)
            } else { read_json(submission_arg)? };
            let report = evaluate_attribution(&inputs, &oracle, &submission)?;
            output(&report, output_path)
        }
        "evaluate-prefix" => {
            let input_path = args.next().ok_or_else(|| usage().to_string())?;
            let oracle_path = args.next().ok_or_else(|| usage().to_string())?;
            let submission_arg = args.next().ok_or_else(|| usage().to_string())?;
            let output_path = args.next().map(PathBuf::from);
            if args.next().is_some() { return Err(usage().into()); }
            let inputs: PrefixCorpus = read_json(input_path)?;
            let oracle: PrefixOracleCorpus = read_json(oracle_path)?;
            let submission: PrefixSubmission = if submission_arg == "oracle-smoke" {
                prefix_oracle_submission(&inputs, &oracle, 0.5)?
            } else { read_json(submission_arg)? };
            let report = evaluate_prefix(&inputs, &oracle, &submission)?;
            output(&report, output_path)
        }
        "score-campaign" => {
            let input_path = args.next().ok_or_else(|| usage().to_string())?;
            let output_path = args.next().map(PathBuf::from);
            if args.next().is_some() { return Err(usage().into()); }
            let campaign: Campaign = read_json(input_path)?;
            let report = score_campaign(&campaign)?;
            output(&report, output_path)
        }
        "validate-harness" => {
            let input_path = args.next().ok_or_else(|| usage().to_string())?;
            let output_path = args.next().map(PathBuf::from);
            if args.next().is_some() { return Err(usage().into()); }
            let corpus: HarnessCorpus = read_json(input_path)?;
            let report = validate_harness(&corpus)?;
            let invalid_cases = report.invalid_cases;
            let evaluated_cases = report.evaluated_cases;
            output(&report, output_path)?;
            if invalid_cases > 0 {
                Err(format!("harness rejected {invalid_cases} of {evaluated_cases} cases"))
            } else {
                Ok(())
            }
        }
        _ => Err(usage().into()),
    }
}

fn main() -> ExitCode {
    match run() {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("FAIL-CLOSED: {error}");
            ExitCode::FAILURE
        }
    }
}
