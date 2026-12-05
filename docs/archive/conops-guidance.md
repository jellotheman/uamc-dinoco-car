# ConOps research for UAMC v2

Archived on 2026-12-02. The [rewrite index](../design/README.md) governs the current
documentation workflow.

A ConOps tells stakeholders how the envisioned system will be used to achieve mission objectives. Describe observable behavior and the roles of the operator and vehicle in time sequence. Significant normal, degraded and fault scenarios reveal who makes decisions, how control changes hands and how the run ends. These scenarios inform requirements and provide a basis for validating the system in its intended setting. [NASA Systems Engineering Handbook, §4.1.1.2.4](https://www.nasa.gov/reference/4-0-system-design-processes/), [FHWA Systems Engineering for ITS, §3.3.5](https://ops.fhwa.dot.gov/seits/sections/section3/3_3_5.html).

NASA Appendix S covers mission and scope, references, assumptions, users,
interfaces, modes, capabilities, operating and support environments, scenarios,
impacts and risks. NASA allows the content and order to vary with the project.
For UAMC, describe the vehicle, its operators and support tools on a marked,
controlled course. Give each scenario a trigger, operator action, vehicle
response and observable outcome where appropriate. Treat event rules as
constraints on one deployment. Keep unresolved expectations open.
[NASA Systems Engineering Handbook, Appendix S](https://www.nasa.gov/reference/system-engineering-handbook-appendix/) ·
[FHWA Systems Engineering for ITS, §3.3.5](https://ops.fhwa.dot.gov/seits/sections/section3/3_3_5.html)

FHWA describes progressively combining and verifying hardware and software,
testing interfaces and assembled behavior at each step, and recording the
configuration and evidence. NASA distinguishes verification against specified
requirements from validation of intended use in a realistic setting. For UAMC,
link each cumulative development increment to the operating scenarios it enables.
Use commissioning evidence to establish physical vehicle readiness.
[FHWA Systems Engineering for ITS, §3.3.9](https://ops.fhwa.dot.gov/seits/sections/section3/3_3_9.html) ·
[NASA Systems Engineering Handbook, §§5.2–5.4](https://www.nasa.gov/reference/5-0-product-realization/)

## Evolving the documents together

FHWA distinguishes phased deployment of a system with stable, specified
requirements from iterative development, in which the team revisits the
ConOps, requirements and design as it learns from an initial capability.
UAMC has a clear overall direction and unresolved course and hardware inputs.
The [rewrite index](../design/README.md#how-the-five-documents-evolve) applies the
iterative approach at project scale.
[FHWA Systems Engineering for ITS, §2.7](https://ops.fhwa.dot.gov/seits/sections/section2/2_7.html)

FHWA's model documents for central traffic signal systems give a concrete
example. They derive user needs and field validation cases from operating
scenarios, then use the needs to derive requirements and verification checks.
The two links let a team trace both technical compliance and intended use.
[FHWA central traffic signal systems example](https://ops.fhwa.dot.gov/publications/fhwahop19019/ch1.htm)

Maintain one set of living documents across cumulative increments. For the next
increment, update the ConOps scenarios, derive measurable system requirements,
assign responsibilities in the architecture, define the interfaces those
responsibilities depend on, and plan the checks in the verification matrix.
Let design and test findings feed back into all affected documents. For later
increments, sketch scenarios, dependencies and open decisions that could affect
today's design. Refine them as constraints and evidence become clearer.
[NASA Systems Engineering Handbook, §4](https://www.nasa.gov/reference/4-0-system-design-processes/).

Record the agreed revisions together in Git when an increment's scope and
verification plan are ready for baselining. When a change affects that baseline,
record why it changed, update the linked documents and identify earlier checks
to rerun. Use stable requirement IDs so each requirement can be traced back to
its originating scenario, rule or constraint and forward to its allocated
component, applicable interface and verification matrix entry. Record the
method, pass criterion, result, tested revision and configuration, and link to
the evidence. Keep pending checks visible and retain earlier results with the
revision they verified.
[NASA Systems Engineering Handbook, §§6.2–6.5](https://www.nasa.gov/reference/6-0-crosscutting-technical-management/),
[FHWA Systems Engineering for ITS, §3.3.9](https://ops.fhwa.dot.gov/seits/sections/section3/3_3_9.html).
