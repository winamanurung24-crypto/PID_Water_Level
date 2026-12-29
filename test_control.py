"""Compile the controller directly from main.c with simulated motor outputs."""
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
src = (ROOT / "Core/Src/main.c").read_text(encoding="utf-8")


def section(first, following):
    start = src.index(first)
    return src[start:src.index(following, start)]


# Replace the two hardware-specific writes, retaining the original Motor_PWM.
program = """
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#define HAL_GPIO_WritePin(port,pins,level) ((void)0)
typedef struct { uint32_t CCR2; } Registers;
static Registers timer;
static struct { Registers *Instance; } htim3 = {&timer};
"""
program += section("typedef enum {", "void SystemClock_Config(void);")
program += section("static float Clamp(", "/* TIM2 untuk LCD")
program += section("static float TinggiTerkalibrasi(", "/* LCD 16x2 paralel.")
program += section("static void Motor_Off(", "static void Show_Status(")
program += (ROOT / "tests/scenarios.c").read_text(encoding="utf-8")

with tempfile.TemporaryDirectory() as folder:
    binary = Path(folder) / "control.exe"
    subprocess.run(["gcc", "-std=c11", "-O2", "-x", "c", "-", "-o", str(binary)],
                   input=program.encode("utf-8"), check=True)
    subprocess.run([str(binary)], check=True)
