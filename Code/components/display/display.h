#pragma once

// status_label is a static string or NULL for the standard command display.
void display_start(int position, const char *status_label, int remembered);
void display_update(int position, const char *status_label, int remembered);
