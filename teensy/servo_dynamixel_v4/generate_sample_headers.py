import os
import re

# === CONFIGURATION ===
SAMPLES_DIR = "./"  # ← adapte si besoin

# Fichiers de sortie
SAMPLE_LIST_FILE = "SampleList.h"
SAMPLE_INCLUDES_FILE = "SampleIncludes.h"

# === SCAN DES FICHIERS ===
sample_files = [
    f for f in os.listdir(SAMPLES_DIR)
    if f.startswith("AudioSample") and f.endswith(".h")
]

sample_names = [f[len("AudioSample"):-len(".h")] for f in sample_files]

# === ÉCRITURE DE SampleList.h ===
with open(SAMPLE_LIST_FILE, "w") as list_file:
    for name in sample_names:
        list_file.write(f"SAMPLE({name})\n")
print(f"✅ {SAMPLE_LIST_FILE} généré avec {len(sample_names)} entrées.")

# === ÉCRITURE DE SampleIncludes.h ===
with open(SAMPLE_INCLUDES_FILE, "w") as includes_file:
    includes_file.write("#define DMAMEM_SAMPLE DMAMEM\n\n")
    for f in sample_files:
        includes_file.write(f'#include "{f}"\n')
print(f"✅ {SAMPLE_INCLUDES_FILE} généré avec {len(sample_files)} includes.")

# === MODIFICATION DES FICHIERS .h POUR UTILISER DMAMEM_SAMPLE ===
for filename in sample_files:
    path = os.path.join(SAMPLES_DIR, filename)
    with open(path, "r") as file:
        content = file.read()

    # Vérifie si DMAMEM_SAMPLE est déjà utilisé
    if "DMAMEM_SAMPLE" in content:
        continue  # déjà modifié

    # Injecte la définition de DMAMEM_SAMPLE si absente
    if "#ifndef DMAMEM_SAMPLE" not in content:
        content = re.sub(
            r"(#endif\s*)$",
            "#ifndef DMAMEM_SAMPLE\n#define DMAMEM_SAMPLE\n#endif\n\n\\1",
            content,
            flags=re.MULTILINE
        )

    # Remplace `const unsigned int AudioSampleXXX[]` → `DMAMEM_SAMPLE const ...`
    content = re.sub(
        r"(const\s+unsigned\s+int\s+AudioSample\w+\s*\[\])",
        r"DMAMEM_SAMPLE \1",
        content
    )

    with open(path, "w") as file:
        file.write(content)

print(f"✅ Fichiers .h modifiés pour stocker les samples en RAM2 via DMAMEM_SAMPLE.")
