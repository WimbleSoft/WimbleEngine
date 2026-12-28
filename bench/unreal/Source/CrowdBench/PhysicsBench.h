#pragma once

#include "CoreMinimal.h"

// Wimble'ın sahne dosyasını Chaos'ta çalıştırır, sonucu aynı kayıt biçiminde yazar. Yöntem: bench/physics_comparison.cpp
//   -bench=physics -scene=<dosya> -out=<kayıt> -threads=7 -iterations=8 -velocity=2 -projection=1 -partition=0
//   -rounds=5 -pace=0|60 [-ccd]
// Kayda girmeyen ölçümler ve hata metni <kayıt>.json dosyasına yazılır: yayın derlemesinde günlük yok.
// Thread'ler çağrılmadan önce yerleştirilmiş olmalı. Dönen değer sürecin çıkış kodudur.
int32 RunPhysicsBench(int32 Threads);
