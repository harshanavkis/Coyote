#!/bin/bash
# A vLLM server in the GPU guest and four apps against it: bash serve.sh [model] (env JIG_MEM)
M=${1:-Qwen/Qwen2.5-7B-Instruct}; P=8000
vllm serve $M --host 127.0.0.1 --port $P --gpu-memory-utilization ${JIG_MEM:-0.85} --max-model-len 8192 > /tmp/serve.log 2>&1 &
S=$!
for i in $(seq 1 360); do curl -sf http://127.0.0.1:$P/health > /dev/null && break; kill -0 $S 2>/dev/null || break; sleep 5; done
if ! curl -sf http://127.0.0.1:$P/health > /dev/null; then
    echo "SERVE FAILED"; grep -iE 'error|exception' /tmp/serve.log | tail -8; kill $S 2>/dev/null; exit 1
fi
echo "server up after $((i * 5)) s ($M)"
curl -s http://127.0.0.1:$P/v1/chat/completions -H 'Content-Type: application/json' -d "{\"model\":\"$M\",
    \"messages\":[{\"role\":\"system\",\"content\":\"You are a concise assistant.\"},{\"role\":\"user\",\"content\":\"In two sentences, why would someone attach a GPU to a different server over a PCIe switch?\"}],
    \"max_tokens\":120,\"temperature\":0}" > /tmp/chat.json
echo "app chat: $(python3 -c "import json; print(json.load(open('/tmp/chat.json'))['choices'][0]['message']['content'][:300].replace(chr(10), ' '))" 2>&1)"
curl -sN http://127.0.0.1:$P/v1/chat/completions -H 'Content-Type: application/json' -d "{\"model\":\"$M\",
    \"messages\":[{\"role\":\"user\",\"content\":\"Count from 1 to 20.\"}],\"max_tokens\":80,\"stream\":true}" > /tmp/stream.txt
echo "app streaming: $(grep -c '^data: {' /tmp/stream.txt) chunks, ends with [DONE]: $(grep -c 'data: \[DONE\]' /tmp/stream.txt)"
curl -s http://127.0.0.1:$P/v1/chat/completions -H 'Content-Type: application/json' -d "{\"model\":\"$M\",
    \"messages\":[{\"role\":\"user\",\"content\":\"Describe the NVIDIA H200 GPU as JSON.\"}],\"max_tokens\":150,\"temperature\":0,
    \"response_format\":{\"type\":\"json_schema\",\"json_schema\":{\"name\":\"gpu\",\"schema\":{\"type\":\"object\",
    \"properties\":{\"name\":{\"type\":\"string\"},\"memory_gb\":{\"type\":\"integer\"},\"vendor\":{\"type\":\"string\"}},
    \"required\":[\"name\",\"memory_gb\",\"vendor\"]}}}}" > /tmp/json.json
echo "app structured output: $(python3 -c "import json; c=json.load(open('/tmp/json.json'))['choices'][0]['message']['content']; print('valid JSON', json.loads(c))" 2>&1 | head -c 300)"
vllm bench serve --backend vllm --model $M --base-url http://127.0.0.1:$P --dataset-name random --random-input-len 512 \
    --random-output-len 128 --num-prompts 100 --max-concurrency 16 2>&1 | \
    grep -E 'Successful requests|Failed requests|Benchmark duration|Output token throughput|Mean TTFT|Mean TPOT' | sed 's/^/bench /'
kill $S; wait $S 2>/dev/null
echo "SERVE DONE"
