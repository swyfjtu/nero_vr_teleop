import time


class FrequencyTimer(object):
    def __init__(self, frequency_rate):
        self.time_available = 1e9 / frequency_rate

    def start_loop(self):
        self.start_time = time.time_ns()

    def end_loop(self):
        wait_time = self.time_available + self.start_time
        remaining_ns = wait_time - time.time_ns()
        if remaining_ns > 0:
            time.sleep(remaining_ns / 1e9)
