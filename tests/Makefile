CXX ?= c++
CXXFLAGS_COMMON = -O2 -Wall -Wextra -Werror -pthread
SDM_CTL_DIR ?= ../../sdm-stl

SRC = ../components/sdm_link/sdm_link_protocol.cpp host_compliance_runner.cpp

.PHONY: all test test-cpp17 test-cpp20 test-python verify clean

all: host_compliance_runner

host_compliance_runner: $(SRC) ../components/sdm_link/sdm_link_protocol.h ../components/sdm_link/sdm_link_audio.h
	$(CXX) -std=c++20 $(CXXFLAGS_COMMON) $(SRC) -o $@

test: test-cpp17 test-cpp20 test-python

test-cpp17:
	$(CXX) -std=c++17 $(CXXFLAGS_COMMON) $(SRC) -o host_compliance_runner_17
	./host_compliance_runner_17 --unit-only
	rm -f host_compliance_runner_17

test-cpp20: host_compliance_runner
	./host_compliance_runner --unit-only

test-python:
	python3 -m py_compile ../components/sdm_link/*.py

verify: host_compliance_runner
	@./host_compliance_runner 39253 & \
	PID=$$!; \
	trap "kill $$PID 2>/dev/null || true" EXIT; \
	sleep 0.25; \
	cd "$(SDM_CTL_DIR)" && go run ./cmd/sdm-ctl --verify-sdm-link 127.0.0.1:39253

clean:
	rm -f host_compliance_runner host_compliance_runner_17 *.o
