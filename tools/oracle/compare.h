#pragma once

// 0 if both files say the same, bit for bit, and say something. 1 if not, and what differs is printed. 2 if one is broken.
int Compare( const char* theirPath, const char* ourPath );

// Copies a file with one bit of its last value changed, to see that it is found.
void Spoil( const char* from, const char* to );
