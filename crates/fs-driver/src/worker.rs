use std::collections::{BTreeMap, VecDeque};
use std::io::Write;
use std::path::PathBuf;
use std::process::{Command, Stdio};
use std::sync::{Arc, Mutex};

use crate::error::{DriverError, Result};
use crate::runner::{JobResult, JobSpec};

#[derive(Debug, Clone)]
pub struct WorkerPool {
    executable: PathBuf,
    jobs: usize,
}

impl WorkerPool {
    pub fn new(executable: PathBuf, jobs: usize) -> Self {
        Self {
            executable,
            jobs: jobs.max(1),
        }
    }

    pub fn run(&self, specs: Vec<JobSpec>) -> Result<Vec<JobResult>> {
        if specs.is_empty() {
            return Ok(Vec::new());
        }
        let queue = Arc::new(Mutex::new(VecDeque::from_iter(
            specs.into_iter().enumerate(),
        )));
        let results = Arc::new(Mutex::new(BTreeMap::new()));
        let workers = self
            .jobs
            .min(queue.lock().map_err(lock_error)?.len())
            .max(1);
        std::thread::scope(|scope| -> Result<()> {
            let mut handles = Vec::new();
            for _ in 0..workers {
                let queue = Arc::clone(&queue);
                let results = Arc::clone(&results);
                let executable = self.executable.clone();
                handles.push(scope.spawn(move || -> Result<()> {
                    loop {
                        let next = queue.lock().map_err(lock_error)?.pop_front();
                        let Some((index, spec)) = next else {
                            return Ok(());
                        };
                        let configuration = spec.configuration.clone();
                        let result = run_worker(&executable, &spec).unwrap_or_else(|error| {
                            JobResult::failed(&configuration, 4, error.to_string())
                        });
                        results.lock().map_err(lock_error)?.insert(index, result);
                    }
                }));
            }
            for handle in handles {
                handle
                    .join()
                    .map_err(|_| DriverError::worker("worker-pool thread failed"))??;
            }
            Ok(())
        })?;
        let ordered = Arc::try_unwrap(results)
            .map_err(|_| DriverError::worker("worker result map is still shared"))?
            .into_inner()
            .map_err(lock_error)?;
        Ok(ordered.into_values().collect())
    }
}

fn lock_error<T>(_: std::sync::PoisonError<T>) -> DriverError {
    DriverError::worker("worker-pool lock was poisoned")
}

fn run_worker(executable: &PathBuf, spec: &JobSpec) -> Result<JobResult> {
    let mut child = Command::new(executable)
        .arg("worker")
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .map_err(|error| DriverError::worker(format!("cannot spawn worker: {error}")))?;
    let payload = serde_json::to_vec(spec)?;
    if let Some(mut stdin) = child.stdin.take() {
        stdin.write_all(&payload).map_err(|error| {
            DriverError::worker(format!("cannot write worker job spec: {error}"))
        })?;
    }
    let output = child
        .wait_with_output()
        .map_err(|error| DriverError::worker(format!("cannot wait for worker: {error}")))?;
    let status = output.status.code();
    if matches!(status, Some(0 | 2 | 3)) {
        let result: JobResult = serde_json::from_slice(&output.stdout).map_err(|error| {
            DriverError::worker(format!(
                "worker returned invalid result JSON: {error}; stdout={} stderr={}",
                String::from_utf8_lossy(&output.stdout),
                String::from_utf8_lossy(&output.stderr)
            ))
        })?;
        return Ok(result);
    }
    let configuration = spec.configuration.clone();
    Ok(JobResult::failed(
        &configuration,
        4,
        format!(
            "worker crash or abort (status {}): {}",
            output.status,
            String::from_utf8_lossy(&output.stderr).trim()
        ),
    ))
}
