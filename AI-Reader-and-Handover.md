# AI reader and handover

Use the downloadable AI reader material to give another assistant a documented foundation for working with ACSL Chrono Simulator. It explains the project's concepts, conventions, workflows, control architecture, and source map, and provides the complete reader-facing Wiki text in one searchable file.

## Download the material

**[Download the AI handover ZIP](https://raw.githubusercontent.com/andrealaffly/acsl-chrono-simulator/main/docs/ai-reader/ACSL_Chrono_AI_Handover.zip)**, then extract it. You can also [browse the AI reader folder](https://github.com/andrealaffly/acsl-chrono-simulator/tree/main/docs/ai-reader).

| File | Purpose |
|---|---|
| [ACSL_Chrono_Agent_Foundation.md](https://raw.githubusercontent.com/andrealaffly/acsl-chrono-simulator/main/docs/ai-reader/ACSL_Chrono_Agent_Foundation.md) | Start here: project knowledge, terminology, distinctions, evidence conventions, and directions to the relevant Wiki pages. |
| [ACSL_Chrono_Wiki_Reader_Reference.md](https://raw.githubusercontent.com/andrealaffly/acsl-chrono-simulator/main/docs/ai-reader/ACSL_Chrono_Wiki_Reader_Reference.md) | Searchable text of all 53 content pages in this documentation edition, including this page. Retains equations, examples, and source citations. |
| [START-HERE-PROMPT.txt](https://raw.githubusercontent.com/andrealaffly/acsl-chrono-simulator/main/docs/ai-reader/START-HERE-PROMPT.txt) | A starting message to copy into a conversation and complete with your task. |
| [README.md](https://raw.githubusercontent.com/andrealaffly/acsl-chrono-simulator/main/docs/ai-reader/README.md) | Instructions for downloading, supplying, and using these documents. |

## Give it to an AI assistant

1. Extract the ZIP and attach **both Markdown reference documents** to the assistant, or place them in its project or workspace.
2. Copy the message from `START-HERE-PROMPT.txt` and describe your task.
3. Supply the operating system, revision, mission, controller, or log when it affects that task.
4. Let the assistant select the relevant pages and approach. With limited context, start with the foundation and retrieve sections of the reader reference as needed.

The reader reference has a page index and markers such as `BEGIN WIKI PAGE: How-to-Use-the-Simulator`. These make it possible to find an individual page without reading the whole document at once. If an assistant cannot retrieve a link, download the files yourself and attach them. Plain Markdown requires no particular AI provider or skill installation.

## What the handover supplies

The documents transfer explicit project knowledge. They give the receiving assistant a basis for explaining the simulator, interpreting supplied artifacts, or investigating a task with its available tools and the user's authorization. They do not transfer private conversation history or give access to a local simulator installation.

Figures remain links to the Wiki's image assets. The small AI handover ZIP contains four text files; it does not embed the 41 Wiki images. For an offline task involving a figure, supply the relevant file from the Wiki's `images/` directory as well.

## Documentation edition

Edition 1.7, prepared on **5 December 2026**, adds controller-independent porting workflows using the existing ordinary QUADM geometric MRAC implementations as the example. The paired flight-stack guide owns receiving adapters. The method-specific two-layer implementation map and related capability entries are checked at `41dc8b09e2021092e33547b55f7c702fa54ffe35`; the source and test-status distinctions remain explicit. The earlier edition added the QUADM adaptive backstepping architecture and theory, with source links to `d8c90e6` and further reading in Chapters 5 and 6. It also includes PID and PD tuning, controller architecture, and book sections on computation and tuning for MRAC and adaptive observers. The reading guides link to chapter slides and worked examples. PID and PD implementation links use `a7cf465e78686add91bbebc5457bde4476af0fa6`. Earlier implementation links retain revision `1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56`.

The reader material covers the public documentation. Internal audit registers and maintainer review records are kept separately. The book and papers are cited, rather than included as full manuscripts.

Return to [Home](Home), the [Technical Reference](Technical-Reference), or [Contributing to the Simulator](Contributing-to-the-Simulator).
