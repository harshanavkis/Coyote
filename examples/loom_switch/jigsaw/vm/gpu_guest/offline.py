# vLLM offline generation in the GPU guest: python3 offline.py [model] (env JIG_MEM: gpu_memory_utilization)
import os, sys, time
from vllm import LLM, SamplingParams
model = sys.argv[1] if len(sys.argv) > 1 and sys.argv[1] else "Qwen/Qwen2.5-0.5B-Instruct"
llm = LLM(model=model, gpu_memory_utilization=float(os.environ.get("JIG_MEM", "0.85")), max_model_len=4096)
prompts = ["Explain what a PCIe BAR is in one sentence.", "Write a haiku about a GPU in a remote server.",
           "What is 17 * 23? Answer with the number only.", "Name three uses of DMA."] * 16
t = time.time(); outs = llm.generate(prompts, SamplingParams(max_tokens=96, temperature=0)); dt = time.time() - t
ntok = sum(len(o.outputs[0].token_ids) for o in outs)
for o in outs[:4]: print("PROMPT:", o.prompt, "\nOUTPUT:", o.outputs[0].text.strip()[:300].replace("\n", " "))
print(f"OFFLINE DONE: {model}, {len(outs)} prompts, {ntok} tokens in {dt:.2f} s = {ntok / dt:.0f} tok/s")
