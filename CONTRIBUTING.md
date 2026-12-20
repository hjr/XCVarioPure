# Contributing to XCVario Pure

## 1. Development Philosophy

XCVario Pure combines open-source development, modern embedded systems engineering and practical experience in gliding.

The project welcomes technically sound contributions, independent experimentation, scientific approaches and innovative ideas that improve the quality, functionality and usability of electronic flight instrumentation.

Our development philosophy is based on:

- Engineering quality rather than feature quantity.
- Robustness, reliability and predictable system behaviour.
- Physical and mathematical correctness.
- Maintainable and sustainable software architecture.
- Evidence-based development and validation.
- Reduction of the pilot's cognitive workload.
- Respect for the engineering effort invested in the project.

Open-source development and sustainable commercial product development are not mutually exclusive. Both contribute to the long-term evolution of XCVario.

## 2. Independent Development

The publicly available XCVario framework provides a foundation for independent software development, hardware extensions, experimental applications and research.

Developers are encouraged to explore new ideas, develop their own solutions and share their findings with the community.

However, a fundamental principle applies:

**XCVario is an open development platform, not a commissioning party, investor or guaranteed commercialisation partner for independent developments.**

Independent development does not imply any commitment by XCVario to provide technical support, integrate functionality, acquire intellectual property, remunerate development efforts or commercialise the resulting products.

Developers should establish their own technical and economic objectives before undertaking substantial development efforts.

For further details, please refer to the [Third-Party Development and Commercial Policy](THIRD_PARTY_DEVELOPMENT.md).

## 3. Discuss Before Developing

Before undertaking substantial development intended for integration into the official XCVario codebase, contributors are encouraged to discuss their proposal with the project maintainers.

Such discussions should address:

- The intended functionality and its practical benefit.
- Compatibility with the existing software architecture.
- Hardware and software dependencies.
- Computational and memory requirements.
- Testing and validation strategies.
- Long-term maintenance implications.
- Alignment with the project roadmap.

Positive feedback or technical interest does not constitute a commitment to accept, integrate, acquire or commercialise a proposed development.

Independent development outside the official codebase remains unaffected.

## 4. Engineering Standards

Contributions intended for upstream integration should follow the established architecture and engineering principles of the project.

Particular attention should be paid to:

- Clear separation of responsibilities between software components.
- Consistent and maintainable interfaces.
- Appropriate use of ESP-IDF and embedded system resources.
- Deterministic and predictable runtime behaviour where required.
- Memory consumption, execution time and task scheduling.
- Thread safety and concurrency.
- Robust error handling and recovery.
- Sensor accuracy, calibration and timing.
- Numerical stability and physical correctness.
- Compatibility with existing hardware and communication interfaces.

New functionality should not unnecessarily compromise existing functionality, system stability or maintainability.

Code should follow the existing coding conventions and formatting configuration of the repository.

## 5. Testing and Validation

XCVario operates in a technically demanding aviation environment. Successful compilation alone is not sufficient evidence of functional correctness.

Depending on the nature of a contribution, appropriate validation may include:

- Unit and regression testing.
- Simulation and recorded flight data replay.
- Hardware-in-the-loop testing.
- Sensor calibration and measurement validation.
- Timing and latency analysis.
- Resource consumption analysis.
- Fault injection and recovery testing.
- Ground testing.
- Controlled flight testing, where appropriate and legally permissible.

Changes affecting sensor fusion, flight data processing, variometer algorithms, navigation, acoustics or pilot guidance should be supported by suitable technical evidence.

Contributors should document known limitations, assumptions, test conditions and unresolved issues.

Experimental functionality should be clearly identified as such.

Acceptance of a contribution into the repository does not constitute certification, airworthiness approval or an assurance of operational safety.

## 6. Submitting Contributions

Contributions should preferably be submitted through GitHub pull requests.

A pull request should:

- Address a clearly defined problem or improvement.
- Contain logically structured and meaningful commits.
- Explain the motivation and technical approach.
- Describe relevant architectural changes.
- Include available test results and validation evidence.
- Identify dependencies, limitations and potential regressions.
- Update relevant documentation where necessary.

Large or unrelated changes should be separated into individual contributions whenever practical.

Contributors are responsible for understanding and reviewing the code they submit, including code produced with the assistance of automated or AI-based development tools.

## 7. Project Governance

The official XCVario product architecture, development roadmap, release strategy and commercial product portfolio are determined by the project maintainers and the respective product owner.

The maintainers reserve the right to accept, reject, request modifications to, postpone or discontinue the upstream integration of proposed contributions.

Decisions may be based on technical quality, architectural compatibility, maintenance effort, resource constraints, product strategy or other relevant considerations.

The availability of a contribution under an open-source license does not create an obligation to incorporate it into the official XCVario product.

## 8. Licensing and Intellectual Property

Contributions to the public repository must be compatible with the applicable repository license.

By submitting a contribution for inclusion, contributors confirm that they have the necessary rights to submit it under the GNU General Public License, version 2 (GPL-2.0).

Contributors must not submit confidential information, proprietary third-party code or other material for which they do not have the necessary distribution rights.

Submission of a contribution does not, by itself, constitute a transfer of copyright ownership or a grant of proprietary relicensing rights.

Any additional licensing arrangements, intellectual property transfers or commercial development agreements must be established separately.

## 9. Commercial Cooperation

XCVario welcomes mutually beneficial commercial and technical cooperation where it supports the sustainable development of the project.

However, XCVario does not operate a business model based on the acquisition of unsolicited third-party developments.

Commercial cooperation, commissioned development, intellectual property acquisition, remuneration, revenue sharing, official product integration and branding arrangements require separate agreements.

No commercial commitment shall be inferred solely from technical discussions, development assistance, access to development resources, testing activities or expressions of interest.

The rights granted under the GPL-2.0 remain unaffected.

## 10. Community and Professional Conduct

Contributors are expected to maintain a constructive, respectful and technically focused working environment.

Technical disagreement is a natural and valuable part of engineering. Arguments should be based on measurable evidence, reproducible results and sound engineering reasoning.

Please also refer to the project's [Code of Conduct](CODE_OF_CONDUCT.md).

## 11. Final Remarks

The long-term success of XCVario depends on technical excellence, responsible engineering, constructive cooperation and a sustainable development model.

We welcome contributions that support these objectives.

Independent innovation is encouraged. Integration into the official product and commercial cooperation are separate decisions.

Nothing in these contribution guidelines modifies or restricts the rights granted under the [GPL-2.0](LICENSE).
