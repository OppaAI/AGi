# Research note — Model election for Grace's brain and mind

_Status: distilled_ <!-- raw | distilled | decided | parked -->
_Date: 2026-12-13_

_Question: Which open-weight models best fit Grace's brain and mind on this PC, and which roles should each handle?_

_Why now: Phase 0 — deciding AIVA's parts and the model choice before building further._

_Scope: brain/chat, back-end/agentic, embeddings/retrieval, and any vision/audio role Grace needs; front-end vs back-end; active vs idle behavior._

_Sources:_

- [Qwen3.6-27B on Dual RTX 3060 12GB](https://specpicks.com/reviews/qwen3-6-27b-dual-rtx-3060-12gb-local-llm-build-2026) — 2026-05/10 — q4_K_M fits 24GB pooled; community ~30–50 tok/s; PCIe split, not linear speed.
- [Best Local LLMs (December 2026)](https://benchlm.ai/best/local-llm) — 2026-12-12 — Qwen3.6-27B is the capability-first candidate; 24GB-class needs a suitable quant; benchmarks are not a runtime test.
- [Best Coding LLM for 24GB VRAM](https://localaimaster.com/vram/best-coding-llm-24gb-vram) — 2026 — Qwen3-Coder 30B (~19GB, 3.3B active MoE, 256K) and Qwen3.8 27B (~18GB) lead; Qwen2.5-Coder 32B (~20GB) is the FIM/completion reference.
- [What is the best coding model on one GPU?](https://aliteq.com/best-local-llm-for-coding-single-gpu) — 2026-11-06 — Qwen3.8 27B Q5_K_M 32K ~21.2GB; vendor reports 61.7 SWE-bench Pro / 73.0 Terminal Bench 2.1; Qwen3-Coder 30B MoE ~19.4–21GB.
- [Best Local LLMs for a 24GB GPU](https://modeltested.com/hardware/24gb-gpu/) — 2026-12 — Qwen3.6 27B scores 97, Gemma 4 31B 93, Qwen3 32B 64, older Gemma 3 27B 40; test setup matters.
- [How much VRAM do you need for local LLMs?](https://www.llamabuilds.ai/guides/how-much-vram-do-you-need) — 2026 — 24GB holds 27–35B at 4–5 bits with 8K–64K context; ~97% of combined memory usable.
- [Dual RTX 3060 pooling](https://specpicks.com/reviews/glm-5-2-dual-rtx-3060-24gb-multi-gpu-local-2026) — 2026-07/10 — ~22GB usable after overhead; dual cards give 1.2–1.5x throughput, not 2x.

_Findings:_

- 24GB pooled is enough for a 27–35B model at Q4–Q5, but two 12GB cards are not one 24GB card: ~22GB usable after runtime overhead, PCIe split, and roughly 1.2–1.5x throughput. Context/KV budget is the real constraint.
- Strong candidates to screen: Qwen3.6-27B or Qwen3.8-27B dense for general/agentic work; Qwen3-Coder 30B-A3B for fast coding/tool use; Qwen2.5-Coder 32B for FIM/completion; Gemma 4 31B as an alternative. Older Gemma 3 27B/Qwen3 32B still work but score lower on current coding tests.
- Vendor numbers use different quantizations, scaffolds, and context. A 27B at Q5 can leave little room for a long agent session; a 30B MoE at Q4 may be faster but has different quality/tool behavior.
- For Grace, screen separate roles before choosing one model: general/agentic reasoning, coding/tool use, and a small/fast model for idle classification or embeddings. The brain/mind split is an architecture decision, not just a benchmark ranking.
- Public benchmarks do not replace an A/B on this PC with the real runtime, quant, context, and a small repo task. Keep human-review results pending until measured.

_Confidence:_ medium (public benchmarks and 24GB guidance, not this hardware/runtime)

_Decision / next step:_ Screen 3 candidates (e.g. Qwen3.6-27B Q4_K_M, Qwen3-Coder 30B Q4_K_M, Gemma 4 31B Q4_K_M) on the same small repo task/context; measure correctness, latency, VRAM/context headroom, and tool behavior. Record results and then decide brain/mind roles.

_Links:_ `diagnostic/scorecard` results; `AIVA/mind` runtime configs; custom AIVA evals; official model cards.