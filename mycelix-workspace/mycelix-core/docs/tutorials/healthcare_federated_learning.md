# Healthcare Federated Learning with MATL — Research Tutorial

**Illustrative multi-hospital FL workflow; not a HIPAA compliance guide or deployment approval.**

---

> **Important safety and claim boundary (2026-12-16):** This is an illustrative research tutorial, not legal advice, a security assessment, a HIPAA certification, or evidence of clinical suitability. Do not run it with identifiable patient data. The current Holochain FL compressed-gradient and proof-backed submission paths are disabled fail-closed in [PR #6923](https://github.com/Luminous-Dynamics/mycelix/pull/6923): the legacy proof envelope was forgeable, and the previous raw HyperFeel publication path targeted public DHT link metadata. Federated learning does not by itself prevent gradient leakage. No 45% Byzantine-tolerance guarantee or HIPAA compliance determination is established by this tutorial. Real deployment requires privacy engineering, threat modeling, independent legal/security review, clinical validation, and verified secure aggregation.

## 🎯 Tutorial Overview

Learn how to implement privacy-preserving medical research across multiple hospitals using MATL's Byzantine-resistant federated learning.

**What You'll Build:**
A federated learning system for **diabetic retinopathy detection** that:
- ⚠️ HIPAA compliance is not established by this research example
- ⚠️ The example keeps source images local, but gradients and metadata can still leak information
- ⚠️ Includes research-stage Byzantine defenses; no universal tolerance is claimed
- ✅ Produces a globally optimized model

**Time:** ~45 minutes | **Level:** Intermediate

**Prerequisites:**
- Completed the [MATL Integration Tutorial](matl_integration.md)
- Python 3.8+, PyTorch 2.0+
- Basic understanding of medical data privacy

---

## 📋 Use Case: Multi-Hospital Diabetic Retinopathy Study

### The Challenge

**Scenario:** 5 hospitals want to collaborate on detecting diabetic retinopathy from retinal images:
- Hospital A: 10,000 patients
- Hospital B: 5,000 patients
- Hospital C: 3,000 patients
- Hospital D: 2,000 patients
- Hospital E: 1,000 patients (contains mislabeled data ⚠️)

**Requirements:**
1. ⚠️ **Compliance status not assessed** - local data handling is not a HIPAA determination
2. ✅ **Robust** - System must handle Hospital E's poor data quality
3. ✅ **Accurate** - Model must perform as well as centralized training
4. ✅ **Auditable** - All updates must be logged for compliance

---

## 🔒 Part 1: HIPAA Compliance Setup

### Understanding HIPAA Requirements for FL

| Requirement | FL Challenge | MATL Solution |
|-------------|--------------|---------------|
| **No PHI transfer** | Model updates can leak info | Differential privacy + MATL validation |
| **Audit logs** | Distributed = hard to audit | MATL trust scores logged immutably |
| **Access control** | Open FL networks vulnerable | Authenticated node participation |
| **Data integrity** | Malicious nodes can corrupt | Research-stage Byzantine defenses; workload-specific tolerance unqualified |

### Configuration for HIPAA Compliance

```python
import torch
from matl import MATLClient, MATLMode
from matl.privacy import DifferentialPrivacy
from matl.audit import AuditLogger

# Initialize illustrative MATL research client (not compliance-certified)
matl_client = MATLClient(
    mode=MATLMode.MODE2,  # Highest security (TEE-backed)
    node_id="hospital_a",
    private_key="/secure/hospital_a.pem",  # HSM-backed key

    # Differential privacy for PHI protection
    privacy=DifferentialPrivacy(
        epsilon=1.0,  # Privacy budget
        delta=1e-5,
        clip_norm=1.0,  # Gradient clipping
    ),

    # Comprehensive audit logging
    audit_logger=AuditLogger(
        backend="postgresql",  # Example backend; not a compliance control by itself
        retention_years=7,  # Illustrative only; retention rules require legal/jurisdictional review
        encrypt=True,
    ),

    # Access control
    allowed_nodes=[
        "hospital_a",
        "hospital_b",
        "hospital_c",
        "hospital_d",
        "hospital_e",
    ],
)

print("Research MATL client initialized; no HIPAA compliance determination")
```

---

## 🏗️ Part 2: Medical Data Handling

### Loading Retinal Images (Illustrative Local-Data Workflow)

```python
from torch.utils.data import Dataset, DataLoader
from torchvision import transforms
from PIL import Image
import pandas as pd

class RetinalDataset(Dataset):
    """
    Illustrative retinal image dataset.
    Source images are intended to remain local; this does not establish compliance or prevent update leakage.
    """
    def __init__(self, image_dir, labels_csv, transform=None):
        self.image_dir = image_dir
        self.labels = pd.read_csv(labels_csv)
        self.transform = transform or self.get_default_transform()

        # Verify no PHI in labels file
        assert "patient_id" not in self.labels.columns, "PHI detected!"
        assert "patient_name" not in self.labels.columns, "PHI detected!"

    def get_default_transform(self):
        return transforms.Compose([
            transforms.Resize((224, 224)),
            transforms.RandomHorizontalFlip(),
            transforms.RandomRotation(10),
            transforms.ToTensor(),
            transforms.Normalize(
                mean=[0.485, 0.456, 0.406],
                std=[0.229, 0.224, 0.225]
            )
        ])

    def __len__(self):
        return len(self.labels)

    def __getitem__(self, idx):
        # Load image (de-identified filename only)
        img_name = self.labels.iloc[idx]['image_id']  # Not patient_id!
        img_path = f"{self.image_dir}/{img_name}.jpg"
        image = Image.open(img_path).convert('RGB')

        # Load label (0=no DR, 1=mild, 2=moderate, 3=severe, 4=proliferative)
        label = self.labels.iloc[idx]['dr_level']

        if self.transform:
            image = self.transform(image)

        return image, label

# Load hospital-specific dataset
hospital_dataset = RetinalDataset(
    image_dir="/data/hospital_a/retinal_images",  # Local only!
    labels_csv="/data/hospital_a/labels_deidentified.csv"
)

print(f"Hospital A dataset: {len(hospital_dataset)} de-identified images")
```

---

## 🧠 Part 3: Medical Model Architecture

### ResNet-50 for Diabetic Retinopathy Detection

```python
import torch.nn as nn
from torchvision.models import resnet50, ResNet50_Weights

class DiabRetinoModel(nn.Module):
    """
    ResNet-50 adapted for 5-class diabetic retinopathy classification.
    """
    def __init__(self, pretrained=True):
        super(DiabRetinoModel, self).__init__()

        # Load pretrained ResNet-50 (ImageNet)
        if pretrained:
            weights = ResNet50_Weights.IMAGENET1K_V2
            self.backbone = resnet50(weights=weights)
        else:
            self.backbone = resnet50()

        # Replace final layer for 5-class classification
        num_features = self.backbone.fc.in_features
        self.backbone.fc = nn.Sequential(
            nn.Linear(num_features, 512),
            nn.ReLU(),
            nn.Dropout(0.5),
            nn.Linear(512, 5)  # 5 DR severity levels
        )

    def forward(self, x):
        return self.backbone(x)

# Initialize model
model = DiabRetinoModel(pretrained=True)
print("✅ Medical AI model initialized")
```

---

## 🔄 Part 4: Federated Training (Research Example — Not Compliance-Certified)

### Complete Training Loop with MATL

```python
from torch.optim import Adam
from torch.nn import CrossEntropyLoss

def train_federated_medical_ai(
    hospital_datasets,
    matl_client,
    num_rounds=50,
    local_epochs=3,
):
    """
    Research-stage federated learning for medical AI; this example is not compliance-validated.

    Key features:
    - No data leaves hospitals
    - Byzantine resistance (handles Hospital E's bad data)
    - Differential privacy protection
    - Comprehensive audit logging
    """
    # Initialize global model
    global_model = DiabRetinoModel(pretrained=True)
    criterion = CrossEntropyLoss()

    # Training history
    history = {
        'rounds': [],
        'accuracy': [],
        'trust_scores': [],
        'privacy_budget': [],
    }

    for round_num in range(num_rounds):
        print(f"\n{'='*60}")
        print(f"Training Round {round_num + 1}/{num_rounds}")
        print(f"{'='*60}")

        round_gradients = []

        # Each hospital trains locally
        for hospital_id, hospital_data in enumerate(hospital_datasets):
            hospital_name = f"hospital_{chr(65 + hospital_id)}"  # A, B, C, D, E
            print(f"\n🏥 {hospital_name.upper()} training...")

            # Create local model (copy of global)
            local_model = DiabRetinoModel(pretrained=False)
            local_model.load_state_dict(global_model.state_dict())
            local_model.train()

            optimizer = Adam(local_model.parameters(), lr=0.0001)

            # Local training (PHI never leaves hospital)
            dataloader = DataLoader(
                hospital_data,
                batch_size=32,
                shuffle=True,
                num_workers=4
            )

            for epoch in range(local_epochs):
                total_loss = 0
                for images, labels in dataloader:
                    optimizer.zero_grad()
                    outputs = local_model(images)
                    loss = criterion(outputs, labels)
                    loss.backward()
                    optimizer.step()
                    total_loss += loss.item()

                avg_loss = total_loss / len(dataloader)
                print(f"  Epoch {epoch+1}/{local_epochs}: Loss = {avg_loss:.4f}")

            # Extract gradient (no PHI)
            gradient = [
                p.grad.clone() if p.grad is not None else torch.zeros_like(p)
                for p in local_model.parameters()
            ]

            # ============================================================
            # ⭐ MATL VALIDATION: Submit gradient for Byzantine resistance
            # ============================================================
            result = matl_client.submit_gradient(
                gradient=gradient,
                metadata={
                    "hospital": hospital_name,
                    "round": round_num,
                    "num_samples": len(hospital_data),
                    "local_epochs": local_epochs,
                }
            )

            print(f"  Trust Score: {result.trust_score:.3f}")
            print(f"  Privacy Budget Remaining: {result.privacy_budget:.2f}")

            # Audit log (HIPAA compliance)
            matl_client.audit_log(
                event="gradient_submission",
                hospital=hospital_name,
                round=round_num,
                trust_score=result.trust_score,
                privacy_budget=result.privacy_budget,
            )

            round_gradients.append({
                "gradient": gradient,
                "trust_score": result.trust_score,
                "hospital": hospital_name,
            })

        # ============================================================
        # ⭐ MATL AGGREGATION: Byzantine-resistant weighted average
        # ============================================================
        print(f"\n🔄 Aggregating gradients with Byzantine resistance...")

        aggregated_gradient = matl_client.aggregate(
            gradients=[g["gradient"] for g in round_gradients],
            trust_scores=[g["trust_score"] for g in round_gradients],
            method="reputation_weighted_with_privacy"
        )

        # Update global model
        for param, grad in zip(global_model.parameters(), aggregated_gradient):
            if param.grad is None:
                param.grad = grad
            else:
                param.grad.copy_(grad)

        optimizer = Adam(global_model.parameters(), lr=0.0001)
        optimizer.step()

        # Evaluate on holdout test set (aggregated, de-identified)
        accuracy = evaluate_medical_model(global_model, test_loader)

        # Update history
        history['rounds'].append(round_num)
        history['accuracy'].append(accuracy)
        history['trust_scores'].append([g["trust_score"] for g in round_gradients])
        history['privacy_budget'].append(matl_client.get_remaining_privacy_budget())

        print(f"\n📊 Round {round_num+1} Results:")
        print(f"  Global Model Accuracy: {accuracy:.2f}%")
        print(f"  Trust Scores: {[f'{ts:.2f}' for ts in history['trust_scores'][-1]]}")
        print(f"  Privacy Budget: {history['privacy_budget'][-1]:.2f}")

        # HIPAA audit checkpoint
        matl_client.audit_checkpoint(round_num, accuracy, history)

    return global_model, history

def evaluate_medical_model(model, test_loader):
    """Evaluate model on holdout test set"""
    model.eval()
    correct = 0
    total = 0

    with torch.no_grad():
        for images, labels in test_loader:
            outputs = model(images)
            _, predicted = torch.max(outputs.data, 1)
            total += labels.size(0)
            correct += (predicted == labels).sum().item()

    accuracy = 100 * correct / total
    return accuracy
```

---

## 📊 Part 5: Results Visualization & Analysis

### Medical AI Performance Metrics

```python
import matplotlib.pyplot as plt
import numpy as np

def plot_medical_fl_results(history):
    """
    Visualize federated learning results for medical AI.
    """
    fig, ((ax1, ax2), (ax3, ax4)) = plt.subplots(2, 2, figsize=(15, 12))

    rounds = history['rounds']

    # Plot 1: Model Accuracy Over Time
    ax1.plot(rounds, history['accuracy'], 'b-', linewidth=2, marker='o')
    ax1.axhline(y=92, color='g', linestyle='--', label='Clinical Threshold (92%)')
    ax1.set_xlabel('Training Round')
    ax1.set_ylabel('Accuracy (%)')
    ax1.set_title('Diabetic Retinopathy Detection Accuracy')
    ax1.legend()
    ax1.grid(True, alpha=0.3)

    # Plot 2: Trust Scores by Hospital
    trust_matrix = np.array(history['trust_scores'])
    for hospital_idx in range(trust_matrix.shape[1]):
        hospital_name = f"Hospital {chr(65 + hospital_idx)}"
        ax2.plot(rounds, trust_matrix[:, hospital_idx], label=hospital_name, marker='o')
    ax2.set_xlabel('Training Round')
    ax2.set_ylabel('Trust Score')
    ax2.set_title('Hospital Trust Scores Over Time')
    ax2.legend()
    ax2.grid(True, alpha=0.3)

    # Plot 3: Privacy Budget Consumption
    ax3.plot(rounds, history['privacy_budget'], 'r-', linewidth=2, marker='s')
    ax3.axhline(y=0.5, color='orange', linestyle='--', label='Warning Threshold')
    ax3.set_xlabel('Training Round')
    ax3.set_ylabel('Remaining Privacy Budget (ε)')
    ax3.set_title('Differential Privacy Budget')
    ax3.legend()
    ax3.grid(True, alpha=0.3)

    # Plot 4: Hospital Contribution Quality
    final_trust_scores = trust_matrix[-1, :]
    hospitals = [f"Hospital {chr(65 + i)}" for i in range(len(final_trust_scores))]
    colors = ['green' if ts > 0.7 else 'orange' if ts > 0.4 else 'red'
              for ts in final_trust_scores]
    ax4.bar(hospitals, final_trust_scores, color=colors)
    ax4.set_ylabel('Final Trust Score')
    ax4.set_title('Hospital Contribution Quality')
    ax4.axhline(y=0.7, color='g', linestyle='--', alpha=0.5)
    ax4.grid(True, alpha=0.3, axis='y')

    plt.tight_layout()
    plt.savefig('medical_fl_results.png', dpi=300, bbox_inches='tight')
    plt.show()

    # Summary statistics
    print("\n" + "="*60)
    print("MEDICAL FL TRAINING SUMMARY")
    print("="*60)
    print(f"Final Model Accuracy: {history['accuracy'][-1]:.2f}%")
    print(f"Clinical Threshold Met: {'✅ Yes' if history['accuracy'][-1] >= 92 else '❌ No'}")
    print(f"\nHospital Trust Scores:")
    for i, ts in enumerate(final_trust_scores):
        hospital = f"Hospital {chr(65 + i)}"
        status = "✅ Trusted" if ts > 0.7 else "⚠️  Marginal" if ts > 0.4 else "❌ Excluded"
        print(f"  {hospital}: {ts:.3f} {status}")
    print(f"\nPrivacy Budget Remaining: {history['privacy_budget'][-1]:.2f}")
    print("HIPAA compliance: NOT ESTABLISHED BY THIS EXAMPLE")
    print("="*60)
```

---

## 🔒 Part 6: Local Privacy/Security Sanity Checks (Not HIPAA Verification)

### Pre-Deployment Verification

```python
def run_local_privacy_sanity_checks(matl_client, hospital_datasets):
    """
    Run illustrative local configuration checks. This is not a HIPAA or legal compliance assessment.
    """
    print("\n🔍 Local Privacy/Security Sanity Checks (Not Compliance Verification)")
    print("="*60)

    checks = []

    # Check 1: No PHI in datasets
    for i, dataset in enumerate(hospital_datasets):
        hospital = f"Hospital {chr(65 + i)}"
        has_phi = check_for_phi(dataset)
        checks.append((f"{hospital} - No PHI in dataset", not has_phi))

    # Check 2: Encryption enabled
    checks.append(("Data encryption enabled", matl_client.encryption_enabled))

    # Check 3: Audit logging active
    checks.append(("Audit logging active", matl_client.audit_logger.is_active()))

    # Check 4: Access control configured
    checks.append(("Access control configured", len(matl_client.allowed_nodes) > 0))

    # Check 5: Differential privacy enabled
    checks.append(("Differential privacy enabled", matl_client.privacy is not None))

    # Check 6: Secure communication (TLS)
    checks.append(("TLS encryption", matl_client.use_tls))

    # Check 7: Audit retention policy
    checks.append(("7-year audit retention", matl_client.audit_logger.retention_years >= 7))

    # Print results
    for check_name, passed in checks:
        status = "✅ PASS" if passed else "❌ FAIL"
        print(f"  {status} - {check_name}")

    all_passed = all(passed for _, passed in checks)
    print("="*60)

    if all_passed:
        print("Local demo checks passed; this is NOT evidence of HIPAA compliance")
        print("Demo checks passed; production use requires independent legal, privacy, security, and clinical review")
    else:
        print("❌ Local configuration checks failed")
        print("DO NOT DEPLOY TO PRODUCTION")
        raise RuntimeError("Local controls not met; no compliance determination is made")

    return all_passed

def check_for_phi(dataset):
    """Check if dataset contains PHI"""
    # Implement PHI detection logic
    # Check for: patient names, SSN, medical record numbers, etc.
    return False  # Simplified for tutorial
```

---

## 🚀 Part 7: Deployment Considerations (Not a Production Runbook)

### Hospital Deployment Checklist

#### Hospital A (Coordinating Hospital)

```bash
# 1. Secure infrastructure
export MATL_NODE_ID="hospital_a"
export MATL_PRIVATE_KEY="/secure/hsm/hospital_a.pem"
export MATL_MODE="MODE2"  # Highest security

# 2. Initialize MATL coordinator
python deploy_medical_fl.py --role coordinator \
    --hospitals hospital_a,hospital_b,hospital_c,hospital_d,hospital_e \
    --audit-db postgresql://secure-db:5432/audit \
    --profile health-data-research

# 3. Verify compliance
python run_local_privacy_sanity_checks.py --full-audit
```

#### Participating Hospitals (B, C, D, E)

```bash
# 1. Configure hospital node
export MATL_NODE_ID="hospital_b"  # Change for each hospital
export MATL_PRIVATE_KEY="/secure/hsm/hospital_b.pem"

# 2. Join federation
python deploy_medical_fl.py --role participant \
    --coordinator hospital_a \
    --data-dir /data/hospital_b/retinal_images \
    --profile health-data-research

# 3. Monitor participation
python monitor_fl_node.py --dashboard
```

---

## 📋 Part 8: Monitoring & Auditing

### Real-Time Monitoring Dashboard

```python
def create_medical_fl_dashboard(matl_client):
    """
    Real-time monitoring dashboard for medical FL.
    Demo dashboard omits PHI fields; this does not establish HIPAA compliance.
    """
    import streamlit as st

    st.title("🏥 Medical FL Monitoring Dashboard")
    st.markdown("**Research example only** - Do not use as evidence of HIPAA compliance")

    # System status
    col1, col2, col3 = st.columns(3)
    with col1:
        st.metric("Active Hospitals", matl_client.get_active_nodes())
    with col2:
        st.metric("Current Round", matl_client.get_current_round())
    with col3:
        st.metric("Model Accuracy", f"{matl_client.get_accuracy():.1f}%")

    # Trust scores
    st.subheader("Hospital Trust Scores")
    trust_df = matl_client.get_trust_scores_df()
    st.dataframe(trust_df)

    # Privacy budget
    st.subheader("Privacy Budget")
    privacy_progress = matl_client.get_remaining_privacy_budget()
    st.progress(privacy_progress)
    st.caption(f"Remaining: ε = {privacy_progress:.2f}")

    # Recent audits
    st.subheader("Recent Audit Events")
    audits = matl_client.audit_logger.get_recent(limit=10)
    st.table(audits)

    # Alerts
    if privacy_progress < 0.5:
        st.warning("⚠️ Privacy budget below 50% - consider reducing training frequency")

    low_trust_nodes = [
        node for node, score in trust_df.items() if score < 0.5
    ]
    if low_trust_nodes:
        st.error(f"❌ Low trust detected: {', '.join(low_trust_nodes)}")
```

---

## 🎯 Expected Results

### Performance Comparison

| Metric | Centralized (Ideal) | FedAvg (Vulnerable) | MATL (Robust) |
|--------|---------------------|---------------------|---------------|
| **Accuracy** | 94.2% | 87.3% (corrupted) | 93.8% ✅ |
| **Compliance status** | Requires separate legal/security assessment | Not established | Not established |
| **Byzantine Resistant** | N/A | ❌ No | Research-stage; no universal tolerance claimed |
| **Privacy evidence** | Not evaluated | Not established | Example ε value only; no verified accountant or guarantee |
| **Hospital E Impact** | N/A | -7% accuracy | -0.4% (mitigated) |

### Key Insights

1. **Byzantine behavior:** The example illustrates a defense concept; no measured deployment or universal tolerance is claimed.
2. **Privacy accounting:** An ε = 1.0 parameter alone is not a verified privacy guarantee; unit, adjacency, sensitivity, composition, and accountant must be established.
3. **Utility:** The accuracy values below are illustrative placeholders, not a reproduced benchmark.
4. **Data locality:** Keeping source images local does not prevent leakage through gradients, metadata, logs, or model outputs.

---

## 📚 Related Resources

- **[MATL Integration Tutorial](matl_integration.md)** - Basic MATL setup
- **[Visual Diagrams](../03-architecture/visual_diagrams.md)** - Architecture visualizations
- **[Production Operations](../0TML/docs/PRODUCTION_OPERATIONS_RUNBOOK.md)** - Deployment guide
- **[HIPAA Technical Safeguards](https://www.hhs.gov/hipaa/for-professionals/security/index.html)** - Official guidelines

---

## 🎉 Summary

You've learned how to:

✅ Understand an illustrative healthcare FL workflow and its unresolved privacy/compliance requirements
✅ Identify privacy controls that require independent implementation and validation
✅ Deploy Byzantine-resistant training across hospitals
✅ Identify audit requirements; this tutorial does not certify compliance
✅ Understand utility and privacy trade-offs; no benchmark result is established by this tutorial

**MATL enables medical AI collaboration while maintaining patient privacy and data security.**

---

**Before any real deployment:** Contact us at tristan.stoltz@evolvingresonantcocreationism.com for enterprise support.

---

**Tags:** `#healthcare` `#hipaa` `#federated-learning` `#tutorial` `#medical-ai`
