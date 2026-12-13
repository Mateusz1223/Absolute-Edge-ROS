# Raport z wykonania zadania

## Scenariusz pomiarowy

Pomiary wykonano w pierwszej fazie misji, tzn. od uruchomienia wszystkich węzłów ROS do obsłużenia czerwonego basenu.

## Mierzone parametry

Do zbadania zachowania węzłów stworzyłem skrypt `analyze_performance.sh`, który mierzy i przedstawia w czasie zużycie procesora i pamięci przez poszczególne węzły oraz częstotliwość wybranych topiców, a opcjonalnie tworzy też flamegrafy węzłów. Skrypt korzysta z narzędzi `pidstat`, `ros2 topic hz` i `py-spy` oraz skryptów pomocniczych `plot_performance.py` i `plot_frequency.py`.

## Pomiary przed wprowadzeniem zmian

### Zużycie CPU
<br>Zużycie CPU - próba 1<br>
<img src="analysis/py_1/cpu_usage.png" alt="Python - Zużycie CPU - próba 1" width="800">

<br>Zużycie CPU - próba 2<br>
<img src="analysis/py_2/cpu_usage.png" alt="Python - Zużycie CPU - próba 2" width="800">

### Zużycie pamięci
<br>Zużycie pamięci - próba 1<br>
<img src="analysis/py_1/memory_usage.png" alt="Python - Zużycie pamięci - próba 1" width="800">

<br>Zużycie pamięci - próba 2<br>
<img src="analysis/py_2/memory_usage.png" alt="Python - Zużycie pamięci - próba 2" width="800">

<br>Zużycie pamięci - bez okna debugowego<br>
<img src="analysis/py_no_debug_show/memory_usage.png" alt="Python - Zużycie pamięci - bez okna debugowego" width="800">

Zużycie pamięci jest stabilne i wynosi ok. 300 MB z włączonym oknem debugowym lub ok. 210 MB z wyłączonym.

### Częstotliwość publikowania topicu /vision/ball_detection/result
<br>Częstotliwość publikowania rezultatu - próba 1<br>
<img src="analysis/py_1/frequency_ball_detection_result.png" alt="Częstotliwość publikowania topicu /vision/ball_detection/result - próba 1" width="800">

<br>Częstotliwość publikowania rezultatu - próba 2<br>
<img src="analysis/py_2/frequency_ball_detection_result.png" alt="Częstotliwość publikowania topicu /vision/ball_detection/result - próba 2" width="800">

Jak widać, częstotliwość publikowania wyników detekcji piłki jest niestabilna i niższa niż oczekiwane 5 Hz. Może to wynikać ze zbyt wolnego działania funkcji `image_callback()` lub zbyt wolnego publikowania obrazów z kamery przez Gazebo z powodu problemów z wydajnością środowiska na mojej maszynie.

Aby wykluczyć drugą możliwość, zbadałem częstotliwość publikowania topicu `/world/hydrolab_built/model/x500_gimbal_0/link/camera_link/sensor/camera/image` poleceniem `gz topic -f -t [topic name]`.

<br>Częstotliwość publikowania obrazu z kamery<br>
<img src="analysis/py_camera_freq/camera_topic_freq.png" alt="Częstotliwość publikowania obrazu z kamery" width="800">

<br>Odpowiadająca jej częstotliwość publikowania wyników detekcji<br>
<img src="analysis/py_camera_freq/frequency_ball_detection_result.png" alt="Odpowiadająca częstotliwość publikowania wyników detekcji" width="800">

Jak widać, wyniki są publikowane nieco rzadziej niż obraz z kamery. Potencjalnie można więc poprawić częstotliwość ich publikowania.

## Wybór węzła

Pomiary pokazują, że najbardziej obciążającym węzłem, zarówno dla CPU, jak i pamięci, jest `ball_detector`. Istnieje też potencjał poprawy częstotliwości publikowania jego wyników. Dlatego postanowiłem w pierwszej kolejności przepisać właśnie ten węzeł na C++.

## Pomiary po podmianie węzła ball_detector na wersję C++

### Zużycie CPU
<br>Zużycie CPU - próba 1<br>
<img src="analysis/cpp_1/cpu_usage.png" alt="C++ - Zużycie CPU - próba 1" width="800">

<br>Zużycie CPU - próba 2<br>
<img src="analysis/cpp_2/cpu_usage.png" alt="C++ - Zużycie CPU - próba 2" width="800">

### Zużycie pamięci
<br>Zużycie pamięci - próba 1<br>
<img src="analysis/cpp_1/memory_usage.png" alt="C++ - Zużycie pamięci - próba 1" width="800">

<br>Zużycie pamięci - próba 2<br>
<img src="analysis/cpp_2/memory_usage.png" alt="C++ - Zużycie pamięci - próba 2" width="800">

<br>Zużycie pamięci - bez okna debugowego<br>
<img src="analysis/cpp_no_debug_show_1/memory_usage.png" alt="C++ - Zużycie pamięci - bez okna debugowego" width="800">

### Częstotliwość publikowania topicu /vision/ball_detection/result
<br>Częstotliwość publikowania rezultatu - próba 1<br>
<img src="analysis/cpp_1/frequency_ball_detection_result.png" alt="C++ - Częstotliwość publikowania topicu /vision/ball_detection/result - próba 1" width="800">

<br>Częstotliwość publikowania rezultatu - próba 2<br>
<img src="analysis/cpp_2/frequency_ball_detection_result.png" alt="C++ - Częstotliwość publikowania topicu /vision/ball_detection/result - próba 2" width="800">

## Wnioski

Dzięki zastosowaniu wydajniejszego języka C++ udało się zaoszczędzić ponad 100 MB pamięci w węźle `ball_detector`, zarówno z włączonym, jak i wyłączonym oknem debugowym. To ponad 33% zysku.

Analiza zużycia CPU nie wykazuje znaczącej poprawy. Tym samym nie udało się zwiększyć częstotliwości publikowania wyników przez `ball_detector`. Nie jest jednak wykluczone, że da się go zoptymalizować.
