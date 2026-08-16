# ITCG Device Preparation and Provisioning Automation
## Software Architecture and Refactoring Design

**Status:** Proposed target architecture  
**Primary language:** Python  
**Test framework:** Robot Framework through the externally installed Autobot framework  
**Architecture style:** Layered / Clean / Ports-and-Adapters inspired architecture  
**Programming model:** Object-oriented design with composition and dependency injection  
**Primary patterns:** Adapter, Strategy, Facade, Command/Operation, Factory/Registry, Dependency Injection

---

# 1. Purpose

This document defines the target software architecture for the existing ITCG device preparation and test-support tool.

The current tool already contains significant functionality and is not expected to be rewritten from scratch.

The goal is to:

1. Refactor existing functionality into clearly defined architectural layers.
2. Preserve all working operations.
3. Preserve the existing strong error handling.
4. Preserve existing operation verification.
5. Make operations individually reusable.
6. Make complex device-preparation workflows composable from reusable operations.
7. Support multiple flashing mechanisms.
8. Support different device/chipset configurations.
9. Integrate cleanly with the existing Autobot test framework.
10. Make the architecture scalable for future ITCG requirements.
11. Allow both Robot tests and optionally a CLI to use the same implementation.
12. Prevent vendor-specific DPS/Trace32 implementation details from leaking into test cases and workflows.

This document should be treated as the architectural guide for refactoring the existing implementation.

---

# 2. Important Instruction for the Implementing Engineer/AI Agent

The list of operations in this document is based on the currently known requirements.

**The existing tool may contain additional operations that were not mentioned while this architecture was being designed.**

Those operations MUST NOT be deleted simply because they are not explicitly listed here.

During refactoring:

> Inventory every existing operation and classify it into the appropriate architectural layer.

Use this decision:

```text
Is it a primitive operation of an external tool?
        |
       YES
        ↓
Infrastructure Adapter
Trace32 / DPS / Autobot


Is it a meaningful device operation?
        |
       YES
        ↓
Domain
Flashing / Provisioning / Device Control


Does it combine multiple device operations in sequence?
        |
       YES
        ↓
Application Workflow


Is it selecting parameters for a device/test?
        |
       YES
        ↓
Profile / Configuration


Is it only exposing functionality to Robot?
        |
       YES
        ↓
Robot API / Keywords
```

Examples of potentially undiscovered existing operations could include:

- device reset variants
- memory erase variants
- additional NVM manipulation
- calibration operations
- additional boot security states
- special manufacturing configuration
- environment configuration
- additional ticket operations
- image validation
- ECU readiness checks
- power-cycle operations
- version verification
- flash integrity verification
- additional DPS operations
- additional Trace32 operations

The implementing agent must classify those operations by responsibility rather than creating new arbitrary utility scripts.

---

# 3. Existing Environment

The following systems already exist independently of this repository.

## 3.1 Autobot

Autobot is installed separately and is maintained by the Autobot team.

It provides existing capabilities including Robot Framework integration and functionality such as:

- test execution
- DoIP communication
- UDS diagnostic communication
- test logging
- reporting
- diagnostic operations
- test result handling

The new architecture must **reuse Autobot**.

It must not reimplement an independent UDS/DoIP stack unless there is a specific technical requirement that Autobot cannot satisfy.

---

## 3.2 Lauterbach Trace32

Trace32 is installed separately, for example under:

```text
C:\T32\
```

It may be controlled through whichever mechanism the existing tool already uses, such as:

- Trace32 RCL/API
- PRACTICE/CMM scripts
- process execution
- existing internal wrappers

Known operations include examples such as:

```text
start Trace32
connect to target
execute CMM/PRACTICE script
reset target
erase memory
flash PTP
read variable
write variable
```

The architecture must not require changing a working Trace32 integration mechanism simply for architectural purity.

The existing implementation should instead be encapsulated behind the Trace32 adapter.

---

## 3.3 DPS

DPS is also installed separately.

Known DPS operations include:

- start/connect to DPS
- flash DPS package
- flash signed package
- flash unsigned package
- apply SBAT
- query operation status
- reset/restart related operations
- existing DPS-specific functionality

A critical known rule is:

```text
DPS UNSIGNED FLASH

Apply SBAT
     ↓
verify SBAT operation
     ↓
flash unsigned package
     ↓
verify flashing
```

This sequence must not be hidden inside unrelated Robot code.

---

# 4. Build Artifacts / SPR

Flashable binaries/packages are downloaded from SPR.

SPR should initially be considered an **external artifact source**.

For example:

```text
SPR
 │
 │ external download
 ▼
C:\builds\build_12345\
 │
 ├── controller.ptp
 ├── signed_package.xxx
 ├── unsigned_package.xxx
 ├── configuration.sbat
 ├── calibration...
 └── other artifacts
```

The architecture should initially consume already-downloaded artifacts.

Do not create a large SPR integration unless automatic SPR downloading is actually a project requirement.

The system should instead contain an `ArtifactResolver` that resolves logical artifacts to actual local files.

---

# 5. Main Architectural Principle

The most important separation is:

```text
TEST
 ↓
WHAT PREPARATION DOES THIS TEST REQUIRE?
 ↓
WORKFLOW
 ↓
WHAT DEVICE OPERATIONS ARE REQUIRED?
 ↓
DOMAIN SERVICES / OPERATIONS
 ↓
HOW IS EACH OPERATION IMPLEMENTED?
 ↓
TOOL ADAPTER
 ↓
TRACE32 / DPS / AUTOBOT
 ↓
DEVICE
```

Another way to express this:

```text
Test layer                = test intent

Application workflow      = orchestration/order

Domain layer              = device semantics

Infrastructure adapters   = vendor/tool mechanics
```

A vendor-specific tool must not know ITCG-specific business logic.

For example:

```text
WRONG

DpsClient.prepare_itcg_1002()
Trace32Client.full_regreen()
Trace32Client.set_mec_for_test()
```

Instead:

```text
CORRECT

PrepareDeviceWorkflow
     ↓
RegreenWorkflow
     ↓
ProvisioningService.set_mec(...)
     ↓
Trace32Adapter
```

---

# 6. Target High-Level Architecture

```text
┌──────────────────────────────────────────────────────────────┐
│                    EXTERNAL AUTOBOT                          │
│                                                              │
│ Robot Framework / DoIP / UDS / Logs / Results               │
└────────────────────────────┬─────────────────────────────────┘
                             │ executes
                             ▼
┌──────────────────────────────────────────────────────────────┐
│                    ITCG TEST CASES                           │
│                                                              │
│ ITCG xxxx.robot                                             │
│                                                              │
│ Prepare Device                                               │
│ Execute ITCG                                                 │
│ Verify ITCG                                                  │
└────────────────────────────┬─────────────────────────────────┘
                             │
                             ▼
┌──────────────────────────────────────────────────────────────┐
│                   INTERFACE / API LAYER                      │
│                                                              │
│ RobotPreparationKeywords                                     │
│ Optional CLI                                                 │
│                                                              │
│ prepare_device()                                             │
│ restore_device()                                             │
│ set_mec()                                                    │
│ arm_secure_boot()                                            │
│ etc.                                                         │
└────────────────────────────┬─────────────────────────────────┘
                             │
                             ▼
┌──────────────────────────────────────────────────────────────┐
│                    APPLICATION LAYER                         │
│                                                              │
│ PrepareDeviceWorkflow                                       │
│ RegreenWorkflow                                             │
│ RestoreDeviceWorkflow                                       │
│ Other future workflows                                      │
│                                                              │
│ Responsible for orchestration and ordering                  │
└─────────────────┬─────────────────────┬──────────────────────┘
                  │                     │
                  ▼                     ▼
┌────────────────────────────┐  ┌─────────────────────────────┐
│       FLASH DOMAIN         │  │    PROVISIONING DOMAIN      │
│                            │  │                             │
│ FlashService               │  │ ProvisioningService         │
│                            │  │                             │
│ Flash strategies:          │  │ MEC                         │
│ - Trace32 PTP              │  │ Regionalization             │
│ - DPS Signed               │  │ Key Provisioning            │
│ - DPS Unsigned             │  │ ARM Secure Boot             │
│                            │  │ DISARM Secure Boot          │
│                            │  │ Authority Ticket            │
│                            │  │ Security Bypass             │
│                            │  │ NVM / configuration         │
│                            │  │ Other discovered operations │
└──────────────┬─────────────┘  └──────────────┬──────────────┘
               │                               │
               └───────────────┬───────────────┘
                               ▼
┌──────────────────────────────────────────────────────────────┐
│                INFRASTRUCTURE / ADAPTERS                     │
│                                                              │
│ Trace32Adapter                                               │
│ DpsAdapter                                                   │
│ AutobotDiagnosticAdapter                                     │
│ ArtifactResolver                                             │
└─────────┬────────────────┬───────────────────┬───────────────┘
          │                │                   │
          ▼                ▼                   ▼
      C:\T32\...       Installed DPS       Autobot APIs
          │                │                   │
          └────────────────┼───────────────────┘
                           ▼
                       ECU / MCU / SoC
```

SPR exists beside the architecture:

```text
SPR
 ↓
Downloaded Build
 ↓
ArtifactResolver
 ↓
FlashRequest / Provisioning artifacts
 ↓
Domain
```

---

# 7. Architecture Layers

## 7.1 Interface Layer

Responsible for exposing functionality to external callers.

Primary interface:

```text
Robot Framework / Autobot
```

Optional interface:

```text
CLI
```

Neither interface should implement business logic.

Example:

```python
class RobotPreparationKeywords:

    def prepare_device(self, device, profile):
        return self.prepare_workflow.execute(
            device=device,
            profile_name=profile,
        )
```

The Robot keyword should not decide whether SBAT is required.

It should not know how Trace32 is started.

It should not know DPS command-line syntax.

---

# 8. Application Layer

The application layer coordinates domain operations.

Primary workflows:

```text
PrepareDeviceWorkflow
RegreenWorkflow
RestoreDeviceWorkflow
```

Potential future workflows:

```text
ManufacturingPreparationWorkflow
SecurityPreparationWorkflow
FlashOnlyWorkflow
RecoveryWorkflow
PostFlashValidationWorkflow
```

Only create these when the existing requirements justify them.

---

# 9. PrepareDeviceWorkflow

This should be the main high-level entry point for test preparation.

Conceptually:

```python
prepare_device(
    device="MCU_A",
    profile="itcg_mec_zero",
)
```

Responsibilities:

1. Load device profile.
2. Load requested preparation profile.
3. Resolve artifacts.
4. Determine base preparation workflow.
5. Execute base workflow.
6. Execute any required test-specific post-preparation operations.
7. Verify final requested device state.
8. Return structured result.

Example:

```text
ITCG requires:

1. full regreen
2. then MEC must be changed to 0

PrepareDeviceWorkflow
       │
       ├── RegreenWorkflow
       │       │
       │       └── MEC becomes 255 as part of normal regreen
       │
       └── test-specific MEC override
               │
               └── MEC = 0
                       │
                       └── verify MEC == 0
```

This prevents duplicating the entire regreen implementation for one ITCG.

---

# 10. Full Regreen Workflow

Full regreen is NOT a flashing method.

It is a complete device bring-up/provisioning workflow.

A conceptual full regreen may look like:

```text
START
  │
  ▼
Precondition checks
  │
  ▼
Establish device/debug state
  │
  ▼
Erase required memory/NVM
  │
  ▼
Flash required software
  │
  ├── Trace32 PTP
  │
  ├── DPS Signed
  │
  └── DPS Unsigned
  │
  ▼
Set manufacturing state
  │
  └── MEC = 255
  │
  ▼
Configure required NVM / flags
  │
  ▼
Regionalization
  │
  ▼
Key Provisioning
  │
  ▼
Secure Boot configuration
  │
  ├── ARM
  │
  └── DISARM where required
  │
  ▼
Other security/device provisioning
  │
  ▼
Reset / reboot
  │
  ▼
Wait for device ready
  │
  ▼
Verify complete resulting state
  │
  ▼
SUCCESS
```

The exact sequence must come from the existing implementation and project requirements.

The refactoring agent must not assume that this conceptual order exactly matches every chipset.

Device/preparation profiles should parameterize differences.

---

# 11. Domain Separation

Two major domain areas are currently known:

```text
Flashing
Provisioning
```

---

# 12. Flashing Domain

The flashing subsystem is responsible for the semantic action:

> Put the required software onto the device using the required flashing mechanism.

Known mechanisms:

```text
Trace32 PTP
DPS Signed Package
DPS Unsigned Package
```

Use the **Strategy Pattern**.

---

# 13. Flash Strategy Interface

Recommended abstraction:

```python
from typing import Protocol

class FlashStrategy(Protocol):

    def flash(
        self,
        request: "FlashRequest",
        context: "OperationContext",
    ) -> "OperationEvidence":
        ...
```

Implementations:

```text
Trace32PtpFlashStrategy
DpsSignedFlashStrategy
DpsUnsignedFlashStrategy
```

---

# 14. Trace32 PTP Flash Strategy

Known `.ptp` package may contain:

```text
Bootloader
Application
Calibration
```

The higher layer should not incorrectly break a PTP into artificial boot/application operations if Trace32 already handles it as one package.

Example:

```python
class Trace32PtpFlashStrategy:

    def __init__(self, trace32):
        self._trace32 = trace32

    def flash(self, request, context):
        self._trace32.connect(request.device)
        result = self._trace32.flash_ptp(
            request.package
        )
        return result
```

Verification must be retained from the existing tool.

---

# 15. DPS Signed Flash Strategy

Conceptual sequence:

```text
Resolve signed package
       ↓
Validate package exists
       ↓
Connect/prepare DPS
       ↓
Flash package
       ↓
Check DPS execution result
       ↓
Verify expected device result
```

Example:

```python
class DpsSignedFlashStrategy:

    def __init__(self, dps):
        self._dps = dps

    def flash(self, request, context):
        return self._dps.flash_package(
            request.package
        )
```

---

# 16. DPS Unsigned Flash Strategy

Unsigned flashing is distinct because SBAT is a prerequisite.

```text
Resolve unsigned package
        │
Resolve SBAT file
        │
        ▼
Apply SBAT through DPS
        │
        ▼
VERIFY SBAT
        │
        ▼
Flash unsigned package through DPS
        │
        ▼
VERIFY FLASH
        │
        ▼
SUCCESS
```

Recommended implementation:

```python
class DpsUnsignedFlashStrategy:

    def __init__(
        self,
        dps,
        operation_runner,
    ):
        self._dps = dps
        self._runner = operation_runner

    def flash(self, request, context):

        self._runner.run(
            ApplySbatOperation(
                sbat=request.sbat
            ),
            context,
        )

        return self._dps.flash_package(
            request.package
        )
```

If the existing implementation already combines SBAT execution and verification safely, preserve it rather than duplicating verification.

---

# 17. FlashService

`FlashService` is the domain facade for flashing.

Example API:

```python
class FlashService:

    def flash(
        self,
        request: FlashRequest,
        context: OperationContext,
    ) -> OperationResult:
        ...
```

It should select the appropriate strategy through a registry/factory.

```text
FlashService
     │
     ▼
FlashStrategyRegistry
     │
     ├── TRACE32_PTP
     ├── DPS_SIGNED
     └── DPS_UNSIGNED
```

Avoid:

```python
if t32 and signed and not unsigned ...
```

with many boolean arguments.

Use explicit flash modes.

---

# 18. Flash Method Enum

Recommended:

```python
class FlashMethod(Enum):
    TRACE32_PTP = auto()
    DPS_SIGNED = auto()
    DPS_UNSIGNED = auto()
```

Additional flashing mechanisms can be added later without changing Robot tests.

---

# 19. Provisioning Domain

Provisioning represents operations that establish the manufacturing/configuration/security state of a device.

Known operations include:

```text
Set MEC
Regionalization
Key Provisioning
ARM Secure Boot
DISARM Secure Boot
Authority Ticket
Clear Authority Ticket
Security Bypass
NVM configuration
Environment NVM
Device flags
Other existing provisioning operations
```

These operations must be reusable both:

1. inside a full regreen workflow
2. independently for a particular ITCG precondition

This is a critical architectural requirement.

---

# 20. Provisioning Example — MEC

MEC is not owned by Regreen.

MEC is a reusable provisioning capability.

Regreen might require:

```text
MEC = 255
```

A specific ITCG might require:

```text
MEC = 0
```

Architecture:

```text
                    SetMecOperation
                           │
                           ▼
                 ProvisioningService
                           │
                           ▼
                  appropriate backend
                           │
                     Trace32 / DPS /
                   other existing method
```

Full regreen:

```text
RegreenWorkflow
      │
      └── SetMecOperation(255)
```

Specific ITCG:

```text
PrepareDeviceWorkflow
      │
      ├── RegreenWorkflow
      │       └── MEC = 255
      │
      └── SetMecOperation(0)
              └── verify MEC == 0
```

The actual MEC manipulation implementation must exist only once.

---

# 21. ProvisioningService

Recommended public facade:

```python
class ProvisioningService:

    def set_mec(self, value, context):
        ...

    def regionalize(self, configuration, context):
        ...

    def provision_keys(self, key_config, context):
        ...

    def arm_secure_boot(self, context):
        ...

    def disarm_secure_boot(self, context):
        ...

    def apply_authority_ticket(self, ticket, context):
        ...

    def clear_authority_ticket(self, context):
        ...

    def apply_security_bypass(self, config, context):
        ...

    def configure_nvm(self, config, context):
        ...
```

The facade should delegate to individual operation implementations.

Do not allow `service.py` to become a 5,000-line implementation.

---

# 22. Individual Provisioning Operations

Recommended internal structure:

```text
provisioning/
├── service.py
├── mec.py
├── regionalization.py
├── key_provisioning.py
├── secure_boot.py
├── authority_ticket.py
├── security_bypass.py
├── nvm.py
└── ...
```

Example classes:

```text
SetMecOperation
RegionalizeOperation
ProvisionKeysOperation
ArmSecureBootOperation
DisarmSecureBootOperation
ApplyAuthorityTicketOperation
ClearAuthorityTicketOperation
ApplySecurityBypassOperation
ConfigureNvmOperation
```

Additional existing operations must be added to the correct module.

---

# 23. Verified Operation Model

The existing implementation already performs strong error handling and verification.

**This behavior must be preserved.**

A useful abstraction is a verified operation lifecycle:

```text
Validate inputs
      ↓
Log operation start
      ↓
Execute operation
      ↓
Capture execution evidence
      ↓
Verify requested state
      ↓
Capture verification evidence
      ↓
Return structured result
```

On error:

```text
Exception
   ↓
Normalize error
   ↓
Capture logs/evidence
   ↓
Run safe recovery if appropriate
   ↓
Return/Raise domain-specific failure
```

---

# 24. Operation Pattern

Use a Command/Operation-style abstraction.

Recommended interface:

```python
class Operation(Protocol):

    @property
    def name(self) -> str:
        ...

    def validate(
        self,
        context: OperationContext,
    ) -> None:
        ...

    def execute(
        self,
        context: OperationContext,
    ) -> OperationEvidence:
        ...

    def verify(
        self,
        context: OperationContext,
        evidence: OperationEvidence,
    ) -> VerificationResult:
        ...
```

Then:

```python
result = operation_runner.run(
    operation,
    context,
)
```

---

# 25. OperationRunner

The `OperationRunner` centralizes behavior that should be consistent for every operation.

Responsibilities:

```text
input validation
structured logging
execution
timing
verification
result creation
error normalization
existing error-handler integration
optional safe recovery
```

Conceptual implementation:

```python
class OperationRunner:

    def run(self, operation, context):

        operation.validate(context)

        self.logger.operation_started(
            operation.name
        )

        try:
            evidence = operation.execute(context)

            verification = operation.verify(
                context,
                evidence,
            )

            if not verification.success:
                raise VerificationError(...)

            return OperationResult.success(...)

        except Exception as exc:
            error = self.error_handler.normalize(
                operation=operation,
                exception=exc,
                context=context,
            )

            raise error
```

This should be adapted around the existing proven error-handling infrastructure rather than replacing it unnecessarily.

---

# 26. Preservation of Existing Error Handling

The current implementation reportedly already contains:

- good exception handling
- meaningful failure reporting
- operation result checking
- post-operation verification
- confirmation that requested state actually changed

These are strengths.

The refactor must preserve them.

The architecture should make them more systematic, not weaker.

For example:

```text
Set MEC = 0
    ↓
execution successful
    ↓
Read MEC
    ↓
Actual = 0?
    │
   YES → SUCCESS
    │
   NO
    ↓
MecVerificationError
```

Similar requirements apply to:

```text
SBAT
flash
regionalization
key provisioning
secure boot
tickets
NVM changes
reset
device readiness
```

Where verification is technically possible, preserve it.

---

# 27. Domain-Specific Errors

Prefer errors such as:

```python
class ItcgAutomationError(Exception):
    pass

class OperationExecutionError(ItcgAutomationError):
    pass

class OperationVerificationError(ItcgAutomationError):
    pass

class FlashError(OperationExecutionError):
    pass

class SbatApplicationError(FlashError):
    pass

class MecConfigurationError(OperationExecutionError):
    pass

class MecVerificationError(OperationVerificationError):
    pass

class RegionalizationError(OperationExecutionError):
    pass

class ProvisioningError(OperationExecutionError):
    pass
```

Vendor exceptions can be retained as underlying causes.

Example:

```text
DpsCommandError
    ↓ converted/wrapped as
SbatApplicationError
```

Do not throw away original diagnostics.

Use exception chaining where appropriate.

---

# 28. Infrastructure Adapters

Adapters isolate the domain/application code from vendor APIs.

Primary adapters:

```text
Trace32Adapter
DpsAdapter
AutobotDiagnosticAdapter
```

---

# 29. Trace32 Adapter

Recommended package:

```text
infrastructure/
└── adapters/
    └── trace32/
        ├── client.py
        ├── config.py
        ├── errors.py
        └── scripts/
```

Potential interface:

```python
class Trace32Client:

    def start(self):
        ...

    def stop(self):
        ...

    def connect(self, target):
        ...

    def disconnect(self):
        ...

    def run_script(
        self,
        script,
        arguments=None,
    ):
        ...

    def reset_target(self):
        ...

    def erase_memory(self, region):
        ...

    def flash_ptp(self, ptp_file):
        ...

    def read_variable(self, name):
        ...

    def write_variable(self, name, value):
        ...
```

Additional existing Trace32 operations should be added here when they are genuinely Trace32 primitives.

Do not add domain concepts such as:

```text
full_regreen()
prepare_itcg()
set_mec_for_test()
```

to this class.

---

# 30. DPS Adapter

Recommended package:

```text
infrastructure/
└── adapters/
    └── dps/
        ├── client.py
        ├── config.py
        └── errors.py
```

Potential API:

```python
class DpsClient:

    def start(self):
        ...

    def stop(self):
        ...

    def connect(self, target):
        ...

    def apply_sbat(self, sbat_file):
        ...

    def flash_package(self, package):
        ...

    def get_operation_status(self):
        ...

    def reset_target(self):
        ...
```

Again:

```text
apply_sbat()
```

is a DPS primitive.

But:

```text
unsigned_flash_workflow()
```

belongs in the flashing domain strategy.

---

# 31. Autobot Integration

Autobot should remain responsible for the functionality that it already owns well.

Potential adapter API:

```python
class AutobotDiagnosticAdapter:

    def wait_device_ready(self, device):
        ...

    def read_did(self, device, did):
        ...

    def write_did(self, device, did, value):
        ...

    def ecu_reset(self, device):
        ...

    def run_routine(
        self,
        device,
        routine_id,
        parameters=None,
    ):
        ...
```

The exact API should be based on existing Autobot functionality.

Do not unnecessarily wrap every Autobot keyword.

Create an adapter only where Python/domain code needs a stable boundary to Autobot.

---

# 32. ArtifactResolver

Responsibilities:

```text
map logical artifact → physical path
validate artifact exists
validate expected extension/type
optionally validate hash/version
produce meaningful missing-artifact error
```

Example API:

```python
class ArtifactResolver:

    def resolve_ptp(
        self,
        build_dir,
        artifact_name=None,
    ) -> Path:
        ...

    def resolve_dps_package(
        self,
        build_dir,
        package_name=None,
    ) -> Path:
        ...

    def resolve_sbat(
        self,
        build_dir,
        sbat_name=None,
    ) -> Path:
        ...
```

Do not make FlashService search the filesystem directly.

---

# 33. Profiles

Profiles define variation.

Code defines behavior.

Profiles define:

```text
which device
which workflow
which flash method
which package
which SBAT
which region
which MEC
which Secure Boot state
which provisioning options
which test-specific overrides
```

Recommended profile categories:

```text
profiles/
├── devices/
├── benches/
└── preparations/
```

---

# 34. Device Profile

Example:

```yaml
device_id: MCU_A

target:
  trace32_name: mcu_a_target
  dps_name: mcu_a

capabilities:
  flash_trace32_ptp: true
  flash_dps: true
  mec: true
  regionalization: true
  key_provisioning: true
  secure_boot: true

diagnostics:
  logical_address: "..."
```

Only include actual required fields.

---

# 35. Environment/Bench Configuration

Vendor paths should not be hardcoded throughout Python.

Example:

```yaml
trace32:
  install_dir: "C:/T32"
  executable: "bin/windows64/t32marm.exe"

dps:
  executable: "C:/Program Files/DPS/dps.exe"

artifacts:
  root: "C:/builds"
```

A bench-specific profile may contain connection details.

---

# 36. Full Regreen Preparation Profile

Example:

```yaml
name: full_regreen_standard

workflow:
  type: full_regreen

flash:
  method: DPS_SIGNED
  package: controller_package

provisioning:
  mec: 255

  regionalization:
    enabled: true
    region: NA

  key_provisioning:
    enabled: true
    key_set: standard

  secure_boot:
    state: ARMED
```

This is an example structure only.

The implementing agent should map actual configuration fields from the current tool.

---

# 37. DPS Unsigned Preparation Profile

```yaml
name: unsigned_flash

workflow:
  type: flash_only

flash:
  method: DPS_UNSIGNED
  package: unsigned_controller_package
  sbat: engineering_sbat
```

The profile declares intent.

The strategy implements:

```text
SBAT → VERIFY → FLASH → VERIFY
```

---

# 38. MEC-Specific Test Profile

Suppose the ITCG requires full regreen, but MEC must finally be `0`.

Do not change the normal regreen MEC from `255`.

Represent it as an override after the standard baseline:

```yaml
name: itcg_mec_zero

base_preparation:
  profile: full_regreen_standard

post_provisioning:
  mec: 0
```

Execution:

```text
Full Regreen
    │
    └── MEC = 255
           ↓
Post-provisioning override
           ↓
MEC = 0
           ↓
Verify MEC = 0
           ↓
Start ITCG
```

This makes the ITCG requirement explicit.

---

# 39. Do Not Turn YAML into a Programming Language

Configuration should express values and selection.

Avoid large arbitrary YAML scripts such as:

```yaml
steps:
  - if: ...
  - goto: ...
  - loop: ...
```

Complex workflow behavior belongs in Python.

Profiles should mainly parameterize behavior.

---

# 40. Recommended Repository Structure

```text
repository/
│
├── itcgs/
│   ├── itcg_1001/
│   │   ├── test.robot
│   │   └── test_config.yaml
│   │
│   ├── itcg_1002/
│   └── ...
│
├── src/
│   └── itcg_automation/
│       │
│       ├── interfaces/
│       │   ├── robot/
│       │   │   └── preparation_keywords.py
│       │   │
│       │   └── cli/
│       │       └── main.py
│       │
│       ├── application/
│       │   ├── workflows/
│       │   │   ├── prepare_device.py
│       │   │   ├── regreen.py
│       │   │   └── restore_device.py
│       │   │
│       │   └── bootstrap.py
│       │
│       ├── domain/
│       │   │
│       │   ├── operations/
│       │   │   ├── base.py
│       │   │   ├── runner.py
│       │   │   ├── context.py
│       │   │   └── result.py
│       │   │
│       │   ├── flashing/
│       │   │   ├── service.py
│       │   │   ├── models.py
│       │   │   ├── strategy.py
│       │   │   ├── registry.py
│       │   │   └── strategies/
│       │   │       ├── trace32_ptp.py
│       │   │       ├── dps_signed.py
│       │   │       └── dps_unsigned.py
│       │   │
│       │   ├── provisioning/
│       │   │   ├── service.py
│       │   │   ├── mec.py
│       │   │   ├── regionalization.py
│       │   │   ├── key_provisioning.py
│       │   │   ├── secure_boot.py
│       │   │   ├── authority_ticket.py
│       │   │   ├── security_bypass.py
│       │   │   ├── nvm.py
│       │   │   └── ...
│       │   │
│       │   └── device/
│       │       ├── service.py
│       │       ├── reset.py
│       │       └── readiness.py
│       │
│       ├── infrastructure/
│       │   │
│       │   ├── adapters/
│       │   │   ├── trace32/
│       │   │   │   ├── client.py
│       │   │   │   ├── config.py
│       │   │   │   ├── errors.py
│       │   │   │   └── scripts/
│       │   │   │
│       │   │   ├── dps/
│       │   │   │   ├── client.py
│       │   │   │   ├── config.py
│       │   │   │   └── errors.py
│       │   │   │
│       │   │   └── autobot/
│       │   │       └── diagnostics.py
│       │   │
│       │   ├── artifacts/
│       │   │   ├── resolver.py
│       │   │   └── manifest.py
│       │   │
│       │   └── configuration/
│       │       ├── loader.py
│       │       └── validation.py
│       │
│       └── common/
│           ├── errors.py
│           ├── logging.py
│           └── types.py
│
├── profiles/
│   ├── devices/
│   ├── benches/
│   └── preparations/
│
└── tests/
    ├── unit/
    ├── integration/
    └── contract/
```

If the existing repository structure is different, migrate incrementally.

Do not perform a disruptive directory rewrite before functionality is mapped.

---

# 41. Composition Root / Bootstrap

Use one location to construct dependencies.

For example:

```python
class Application:

    def __init__(self, ...):
        self.prepare_device = ...
```

`bootstrap.py` can:

```text
Load environment config
       ↓
Construct Trace32Client
       ↓
Construct DpsClient
       ↓
Construct Autobot adapter
       ↓
Construct flash strategies
       ↓
Construct FlashService
       ↓
Construct provisioning operations
       ↓
Construct ProvisioningService
       ↓
Construct RegreenWorkflow
       ↓
Construct PrepareDeviceWorkflow
       ↓
Expose Robot facade / CLI
```

This implements Dependency Injection cleanly.

---

# 42. UML — Main Class Relationships

```mermaid
classDiagram

class RobotPreparationKeywords {
    +prepare_device(device, profile)
    +restore_device(device, profile)
}

class PrepareDeviceWorkflow {
    +execute(device, profile)
}

class RegreenWorkflow {
    +execute(context, profile)
}

class FlashService {
    +flash(request, context)
}

class FlashStrategy {
    <<interface>>
    +flash(request, context)
}

class Trace32PtpFlashStrategy
class DpsSignedFlashStrategy
class DpsUnsignedFlashStrategy

class ProvisioningService {
    +set_mec(value, context)
    +regionalize(config, context)
    +provision_keys(config, context)
    +arm_secure_boot(context)
    +disarm_secure_boot(context)
    +apply_authority_ticket(ticket, context)
    +clear_authority_ticket(context)
    +apply_security_bypass(config, context)
}

class OperationRunner {
    +run(operation, context)
}

class Trace32Client {
    +start()
    +connect(target)
    +run_script(script)
    +flash_ptp(file)
    +reset_target()
    +read_variable(name)
    +write_variable(name, value)
}

class DpsClient {
    +start()
    +connect(target)
    +apply_sbat(file)
    +flash_package(file)
    +get_operation_status()
}

class AutobotDiagnosticAdapter {
    +wait_device_ready(device)
    +read_did(device, did)
    +write_did(device, did, value)
    +ecu_reset(device)
}

RobotPreparationKeywords --> PrepareDeviceWorkflow

PrepareDeviceWorkflow --> RegreenWorkflow
PrepareDeviceWorkflow --> ProvisioningService
PrepareDeviceWorkflow --> FlashService

RegreenWorkflow --> FlashService
RegreenWorkflow --> ProvisioningService
RegreenWorkflow --> OperationRunner

FlashService --> FlashStrategy

FlashStrategy <|.. Trace32PtpFlashStrategy
FlashStrategy <|.. DpsSignedFlashStrategy
FlashStrategy <|.. DpsUnsignedFlashStrategy

Trace32PtpFlashStrategy --> Trace32Client
DpsSignedFlashStrategy --> DpsClient
DpsUnsignedFlashStrategy --> DpsClient

ProvisioningService --> OperationRunner
ProvisioningService --> Trace32Client
ProvisioningService --> DpsClient
ProvisioningService --> AutobotDiagnosticAdapter
```

The exact provisioning-to-adapter dependencies should match reality.

For example, if MEC uses Trace32, `SetMecOperation` uses `Trace32Client`.

If regionalization uses DPS, `RegionalizeOperation` uses `DpsClient`.

If verification uses DoIP, it may use `AutobotDiagnosticAdapter`.

---

# 43. Sequence — Full Regreen

```mermaid
sequenceDiagram

participant Robot
participant Prepare as PrepareDeviceWorkflow
participant Regreen as RegreenWorkflow
participant Flash as FlashService
participant Prov as ProvisioningService
participant Runner as OperationRunner
participant T32 as Trace32Client
participant DPS as DpsClient
participant Auto as Autobot
participant ECU

Robot->>Prepare: prepare_device(MCU_A, full_regreen)

Prepare->>Regreen: execute(profile)

Regreen->>Flash: flash(profile.flash)

alt Trace32 PTP
    Flash->>T32: flash_ptp(...)
    T32->>ECU: program device
else DPS Signed
    Flash->>DPS: flash_package(...)
    DPS->>ECU: program device
else DPS Unsigned
    Flash->>DPS: apply_sbat(...)
    DPS->>ECU: apply security prerequisite
    Flash->>DPS: flash_package(...)
    DPS->>ECU: program device
end

Regreen->>Prov: set_mec(255)
Prov->>Runner: execute + verify MEC operation

Regreen->>Prov: regionalize(...)
Prov->>Runner: execute + verify

Regreen->>Prov: provision_keys(...)
Prov->>Runner: execute + verify

Regreen->>Prov: arm_secure_boot()
Prov->>Runner: execute + verify

Regreen->>Auto: wait_device_ready()
Auto->>ECU: diagnostic readiness check

Regreen-->>Prepare: success
Prepare-->>Robot: preparation result
```

---

# 44. Sequence — Full Regreen Followed by MEC=0 Test Override

```mermaid
sequenceDiagram

participant Robot
participant Prepare as PrepareDeviceWorkflow
participant Regreen as RegreenWorkflow
participant Prov as ProvisioningService
participant ECU

Robot->>Prepare: prepare_device(MCU_A, itcg_mec_zero)

Prepare->>Regreen: execute(full_regreen_profile)

Regreen->>Prov: set_mec(255)
Prov->>ECU: configure MEC
Prov->>ECU: read/verify MEC=255

Regreen-->>Prepare: baseline ready

Prepare->>Prov: set_mec(0)
Prov->>ECU: configure MEC
Prov->>ECU: read/verify MEC=0

Prepare-->>Robot: preparation successful
```

This is preferred over creating a second copy of full regreen.

---

# 45. Data Flow

```text
Robot Test
   │
   │ Device + Preparation Profile
   ▼
PrepareDeviceWorkflow
   │
   ├──────────────► ConfigurationLoader
   │                  │
   │                  ├── DeviceProfile
   │                  ├── BenchProfile
   │                  └── PreparationProfile
   │
   ├──────────────► ArtifactResolver
   │                  │
   │                  └── physical artifact paths
   │
   ▼
Workflow / Domain Operation
   │
   ├── FlashRequest
   ├── Provisioning request
   └── Device operation
   │
   ▼
OperationRunner
   │
   ├── execute
   ├── verify
   ├── log
   └── normalize errors
   │
   ▼
Adapter
   │
   ▼
External Tool
   │
   ▼
Device
   │
   ▼
Verification evidence
   │
   ▼
OperationResult
   │
   ▼
Workflow result
   │
   ▼
Robot / Autobot report
```

---

# 46. Core Data Objects

Avoid large functions containing many unrelated primitive parameters.

Use typed objects.

Example:

```python
@dataclass(frozen=True)
class FlashRequest:
    device_id: str
    method: FlashMethod
    package: Path
    sbat: Path | None = None
```

Example:

```python
@dataclass
class OperationContext:
    device_id: str
    bench_id: str
    build_dir: Path
    correlation_id: str
```

Example:

```python
@dataclass
class VerificationResult:
    success: bool
    expected: object | None = None
    actual: object | None = None
    details: dict = field(default_factory=dict)
```

Example:

```python
@dataclass
class OperationResult:
    operation_name: str
    success: bool
    execution_evidence: object | None
    verification: VerificationResult | None
    duration_seconds: float
```

---

# 47. OOP Principles

## Encapsulation

Vendor mechanics remain inside adapters.

Example:

```text
Trace32Client
```

knows:

```text
Trace32 executable
RCL connection
CMM syntax
timeouts
vendor errors
```

Other components call:

```python
trace32.flash_ptp(...)
```

without knowing those details.

---

# 48. Favor Composition Over Inheritance

Use:

```python
class RegreenWorkflow:

    def __init__(
        self,
        flash_service,
        provisioning_service,
        device_service,
        operation_runner,
    ):
        ...
```

Regreen **has** services.

Avoid deep trees such as:

```text
Tool
 ↓
FlashTool
 ↓
DebuggerFlashTool
 ↓
AutomotiveDebugger
 ↓
Trace32AutomotiveDebugger
```

unless a real requirement justifies them.

---

# 49. SOLID Mapping

## Single Responsibility

```text
Trace32Client
→ Trace32 interaction

DpsClient
→ DPS interaction

SetMecOperation
→ MEC configuration

DpsUnsignedFlashStrategy
→ unsigned DPS flash process

RegreenWorkflow
→ regreen sequence

PrepareDeviceWorkflow
→ test preparation orchestration
```

## Open/Closed

A new flash mechanism should be added as:

```text
NewFlashStrategy
```

without modifying every workflow.

## Liskov Substitution

All flash strategies satisfy the same contract.

## Interface Segregation

Do not create one giant:

```text
DeviceTool
```

with every possible feature.

## Dependency Inversion

High-level workflows depend on abstractions/services, not directly on:

```text
dps.exe
t32.exe
CMM syntax
```

---

# 50. Design Patterns

## Adapter

Used for:

```text
Trace32
DPS
Autobot
```

## Strategy

Used for:

```text
Trace32 PTP flashing
DPS signed flashing
DPS unsigned flashing
```

## Facade

Used by:

```text
PrepareDeviceWorkflow
ProvisioningService
FlashService
```

They expose simpler interfaces over multiple lower-level components.

## Command / Operation

Used for independently executable and verifiable operations such as:

```text
Set MEC
Regionalize
Provision Keys
Apply SBAT
ARM Secure Boot
```

## Factory / Registry

Used to select flash strategies.

## Dependency Injection

Used when constructing workflows/services/adapters.

---

# 51. Logging

Logging should be structured around operations.

Example:

```text
[PrepareDevice]
device=MCU_A
profile=itcg_mec_zero

[Regreen]
START

[Flash]
strategy=DPS_SIGNED
package=...
SUCCESS

[MEC]
requested=255
actual=255
SUCCESS

[Regionalization]
requested=NA
actual=NA
SUCCESS

[SecureBoot]
requested=ARMED
actual=ARMED
SUCCESS

[Regreen]
SUCCESS

[MEC]
requested=0
actual=0
SUCCESS

[PrepareDevice]
SUCCESS
```

Autobot remains responsible for overall test reporting.

The ITCG preparation framework provides detailed operation logs that Autobot can capture.

---

# 52. Verification Policy

Verification is part of the operation contract.

Examples:

```text
Flash
→ verify result/version/hash/state where supported

MEC
→ read MEC and compare

Regionalization
→ read configuration and compare

Key Provisioning
→ verify expected key/provisioning state

Secure Boot
→ verify resulting secure boot state

Authority Ticket
→ verify ticket active/cleared

Reset
→ verify device became ready
```

Some operations may have only tool-level verification if direct device-state verification is technically impossible.

That limitation should be explicit.

---

# 53. Retry Policy

Do not blindly retry every operation.

Some provisioning/flashing actions may not be safe to repeat automatically.

Retries should therefore be operation-specific.

Example:

```text
Read diagnostic state
→ safe to retry

Wait device ready
→ safe to retry

Reconnect Trace32
→ may be safe

Provision security keys
→ do NOT automatically retry unless verified safe

Flash operation
→ retry only according to established project rules
```

Retry policy should be configurable or encoded per operation where needed.

---

# 54. CLI

A CLI is optional but useful.

It must not contain separate implementations.

Example:

```text
itcg-tool prepare MCU_A --profile full_regreen_standard
```

or:

```text
itcg-tool provision set-mec MCU_A 0
```

Call path:

```text
CLI
 ↓
same application workflows/services
 ↓
same adapters
```

Robot and CLI must not maintain duplicate implementations.

---

# 55. Dependency Direction

This rule should be enforced:

```text
Interfaces
    ↓
Application
    ↓
Domain
    ↓
Infrastructure abstractions/adapters
    ↓
External systems
```

Infrastructure must never call upward into ITCG workflows.

Examples of forbidden dependencies:

```text
DpsClient → RegreenWorkflow          WRONG

Trace32Client → ITCG test            WRONG

Provisioning operation → Robot file WRONG
```

---

# 56. Refactoring Strategy for Existing Tool

Do NOT rewrite everything at once.

Use incremental refactoring.

## Phase 1 — Inventory

Identify every current function/script/class.

Classify each as:

```text
Adapter primitive
Flash operation
Provisioning operation
Device operation
Workflow
Robot interface
Configuration
Artifact handling
```

Document current dependencies.

---

## Phase 2 — Protect Existing Behavior

Before moving important operations, capture existing behavior with tests where possible.

Especially:

```text
MEC
SBAT
signed flash
unsigned flash
PTP flash
regionalization
key provisioning
Secure Boot
authority ticket
security bypass
regreen
```

Do not refactor critical working behavior without preserving its tests and verification.

---

## Phase 3 — Extract Adapters

Move/wrap:

```text
Trace32-specific code
DPS-specific code
Autobot-specific calls
```

behind adapter interfaces.

Do not rewrite working vendor interactions unless necessary.

---

## Phase 4 — Extract Reusable Operations

Move device semantics into domain operations:

```text
SetMecOperation
RegionalizeOperation
ProvisionKeysOperation
...
```

Where existing functions already perform execution + verification, reuse those functions.

---

## Phase 5 — Introduce Flash Strategies

Create:

```text
Trace32PtpFlashStrategy
DpsSignedFlashStrategy
DpsUnsignedFlashStrategy
```

Move selection logic out of Robot/test scripts.

---

## Phase 6 — Refactor Full Regreen

Replace duplicated low-level implementation with composition of domain operations.

Example:

```text
RegreenWorkflow
   ├── flash
   ├── MEC
   ├── regionalization
   ├── key provisioning
   ├── secure boot
   └── device verification
```

---

## Phase 7 — Introduce PrepareDeviceWorkflow

Make test-specific preconditions use:

```text
base preparation
+
test-specific overrides
```

instead of duplicated workflows.

---

## Phase 8 — Simplify Robot Tests

Robot files should eventually contain intent-oriented keywords.

Example:

```robot
Prepare Device    MCU_A    itcg_mec_zero
Execute ITCG
Verify Result
```

---

# 57. Handling Operations Missing from This Document

When an undocumented existing operation is found, use this classification.

### Example A

Existing function:

```python
clear_environment_nvm()
```

Question:

Is this a reusable device configuration/provisioning operation?

Yes.

Place under:

```text
domain/provisioning/nvm.py
```

---

### Example B

Existing function:

```python
t32_read_memory(...)
```

This is a Trace32 primitive.

Place under:

```text
infrastructure/adapters/trace32/client.py
```

---

### Example C

Existing function:

```python
prepare_controller_for_secure_boot_test(...)
```

Inspect it.

If it performs:

```text
regreen
+
special secure boot state
+
MEC override
```

then it is an application workflow/profile composition.

Do not put it in an adapter.

---

# 58. Testing Strategy

## Unit Tests

Unit-test domain logic without real hardware.

Examples:

```text
DPS unsigned strategy calls SBAT before flash
FlashService chooses correct strategy
Regreen performs expected sequence
MEC override runs after full regreen
verification failure produces correct exception
```

Use fake/mock adapters.

---

# 59. Adapter Tests

Test vendor adapters independently where possible.

Examples:

```text
DpsClient command construction
Trace32 script invocation
exit-code parsing
error conversion
timeout handling
```

---

# 60. Integration Tests

Bench integration tests should verify:

```text
real Trace32 communication
real DPS flashing
real SBAT operation
real MEC manipulation
real Autobot verification
```

These should be fewer than unit tests because they require hardware.

---

# 61. Workflow Tests

Using fake adapters:

```text
FullRegreen
expected call order:

Flash
→ MEC 255
→ Regionalization
→ Key Provisioning
→ Secure Boot
→ Reset
→ Ready verification
```

MEC test:

```text
Regreen
→ MEC 255
→ post override MEC 0
→ verify 0
```

---

# 62. Architecture Anti-Patterns to Avoid

Do not create:

```python
flash_device(
    use_t32=True,
    dps=False,
    signed=False,
    unsigned=True,
    apply_sbat=True,
    regreen=True,
    regionalize=True,
    provision_keys=True,
)
```

This creates combinatorial complexity.

Use explicit strategies and profiles.

---

Do not create:

```text
utils.py
```

containing:

```text
flash
MEC
SBAT
regionalization
T32
DPS
tickets
```

Generic utility modules eventually become dumping grounds.

---

Do not make Robot execute many independent scripts:

```robot
Run Process    set_mec.py
Run Process    flash.py
Run Process    keys.py
...
```

Robot should use the Python API/workflow.

---

Do not put test-specific logic into adapters.

---

Do not duplicate existing verification in a weaker form.

---

# 63. Scalability Example

Suppose a future requirement introduces:

```text
NewVendorFlashTool
```

Add:

```text
infrastructure/adapters/new_vendor/
```

and:

```text
domain/flashing/strategies/new_vendor.py
```

Register:

```text
FlashMethod.NEW_VENDOR
```

Full regreen remains unchanged.

Robot tests remain unchanged.

---

Suppose a future ITCG requires:

```text
MEC=5
DISARM Secure Boot
Apply Authority Ticket
No flashing
```

Create a preparation profile referencing those existing operations.

No new Trace32/DPS implementation should be required unless the device uses a different backend.

---

# 64. Architectural Definition of Done

The refactored framework should satisfy the following:

- [ ] Existing supported operations remain available.
- [ ] Existing verification behavior remains available.
- [ ] Existing error diagnostics are preserved or improved.
- [ ] Trace32-specific code is isolated.
- [ ] DPS-specific code is isolated.
- [ ] Autobot functionality is reused instead of duplicated.
- [ ] Flashing mechanisms use explicit strategies.
- [ ] DPS unsigned flashing includes mandatory SBAT sequencing.
- [ ] Provisioning operations are individually reusable.
- [ ] Full regreen composes reusable operations.
- [ ] MEC can be used both inside full regreen and independently.
- [ ] Regionalization can be used both inside workflows and independently.
- [ ] Key provisioning can be used both inside workflows and independently.
- [ ] Secure Boot operations can be reused independently.
- [ ] Authority/security operations can be reused independently.
- [ ] Robot tests do not contain vendor-tool implementation details.
- [ ] Artifact resolution is separated from flashing.
- [ ] Tool paths are externally configurable.
- [ ] High-level components use dependency injection.
- [ ] Critical domain logic is unit-testable without hardware.
- [ ] Existing additional operations are classified into appropriate modules rather than lost.

---

# 65. Final Mental Model

The implementing engineer/AI agent should keep this model in mind:

```text
AUTOBOT / ROBOT
       │
       ▼
"What does this ITCG need?"
       │
       ▼
PrepareDeviceWorkflow
       │
       ▼
"What complete procedure should run?"
       │
       ├── Full Regreen
       ├── Flash Only
       ├── Provision Only
       └── Base workflow + test overrides
       │
       ▼
"What reusable device operations are required?"
       │
       ├───────────────┐
       ▼               ▼
   Flashing        Provisioning
       │               │
       │          MEC
       │          Regionalization
       │          Keys
       │          Secure Boot
       │          Tickets
       │          Bypass
       │          NVM
       │          ...
       │
       ▼
"Which implementation/tool performs this?"
       │
       ├── Trace32 adapter
       ├── DPS adapter
       └── Autobot adapter
       │
       ▼
External software / ECU
```

The architectural boundary can be summarized in four sentences:

**Trace32 and DPS adapters know HOW to operate their respective tools.**

**Flashing and Provisioning components know WHAT device-level operation is being performed.**

**Workflows know IN WHAT ORDER reusable operations must execute.**

**Robot/ITCG tests know WHY the preparation is required, but should not know its low-level implementation.**

This distinction is the foundation of the architecture.

---

# 66. Implementation Priority

The recommended implementation/refactoring order is:

```text
1. Inventory existing functionality
        ↓
2. Preserve tests/error handling/verification
        ↓
3. Establish Trace32 and DPS adapter boundaries
        ↓
4. Establish Operation + OperationRunner model
        ↓
5. Extract reusable provisioning operations
        ↓
6. Introduce flash strategies
        ↓
7. Refactor Full Regreen to composition
        ↓
8. Implement PrepareDeviceWorkflow
        ↓
9. Move test-specific differences to profiles
        ↓
10. Simplify Robot keywords/tests
        ↓
11. Add CLI only if useful
```

Do not begin by rewriting all existing code.

The safest architecture migration is to place clear boundaries around known-good functionality first, then gradually move orchestration and decision logic into the new layers.
