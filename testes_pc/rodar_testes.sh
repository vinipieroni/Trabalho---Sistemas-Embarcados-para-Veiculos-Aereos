#!/bin/sh
# Compila o controlador de voo no PC com bibliotecas falsas (mock) do Arduino e roda os testes.
# Uso: sh testes_pc/rodar_testes.sh   (precisa do g++)
set -e
cd "$(dirname "$0")"
INO=../YMFC-AL_Flight_controller/YMFC-AL_Flight_controller.ino
# A IDE do Arduino gera os prototipos das funcoes sozinha; aqui fazemos isso manualmente.
{
  echo '#include "Arduino.h"'
  grep -E '^(void|int) [a-z_]+\(' "$INO" | grep -v '^void setup\|^void loop' | sed 's/{.*$/;/'
  echo "#line 1 \"YMFC-AL_Flight_controller.ino\""
  cat "$INO"
} > fc_gerado.cpp
g++ -std=gnu++11 -Wall -Imock teste_controlador.cpp -o teste_controlador
./teste_controlador
rm -f fc_gerado.cpp teste_controlador
