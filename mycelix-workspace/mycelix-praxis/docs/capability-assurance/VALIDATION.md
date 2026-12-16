# Local validation

From the Mycelix repository root:

~~~bash
python -m pip install -r mycelix-workspace/mycelix-praxis/scripts/requirements-capability-assurance.txt
python mycelix-workspace/mycelix-praxis/scripts/validate_capability_assurance.py
~~~

Expected output:

- all four Draft 2020-12 schemas are valid;
- all four positive fixtures pass schema and semantic checks;
- twenty-eight deliberate negative controls are rejected.

This is a local contract/fixture check. It does not establish that a credential signature is valid, that an issuer or assessor is authorized, that a human actually performed the task, that an assessment is psychometrically valid, or that the existing Holochain credential zome is production-ready.
