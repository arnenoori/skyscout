# llm_agent

Turns a sentence into a checked mission plan with OpenAI or Gemini.

It reads `OPENAI_API_KEY` or `GEMINI_API_KEY`. The `llm_provider` parameter picks `openai` (default) or `gemini`, `model` picks another model than the default in `llm_client.py`, and `api_key` overrides the key from the environment. Without a key, or when the answer fails the checks, it publishes a fixed grid search instead.

- `llm_client.py`: the prompt, the two clients and the plan checks
- `mission_templates.py` and `weather_client.py`: written, but [not used yet](../../../docs/ARCHITECTURE.md#not-built)
- `try_llm.py`: sends five sentences to the live model
