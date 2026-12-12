SRC = test_host.cpp ../pedal_osc/osc.cpp ../pedal_osc/params.cpp ../pedal_osc/control.cpp ../pedal_osc/presets.cpp

test_host: $(SRC) ../pedal_osc/*.h
	g++ -std=c++17 -O1 -g -Wall -Wextra -fsanitize=address,undefined $(SRC) -o $@ -lm

run: test_host
	./test_host

clean:
	rm -f test_host *.wav
