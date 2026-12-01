#ifndef ERRORS_HPP
#define ERRORS_HPP

enum class ErrorCode {
	FINE,
	BAD,
	REALBAD,
	FUCKED
};

enum class RoverState {
	FINE,
	RECOVERING,
	BROKEN,
	DEAD
};

#endif
