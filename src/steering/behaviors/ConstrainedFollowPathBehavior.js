import { SteeringBehavior } from '../SteeringBehavior.js';
import { Path } from '../Path.js';
import { Vector3 } from '../../math/Vector3.js';
import { LineSegment } from '../../math/LineSegment.js';
import { SeekBehavior } from './SeekBehavior.js';
import { ArriveBehavior } from './ArriveBehavior.js';

const translation = new Vector3();
const predictedPosition = new Vector3();
const normalPoint = new Vector3();
const lineSegment = new LineSegment();
const closestNormalPoint = new Vector3();

/**
* This steering behavior moves a vehicle along a series of waypoints forming a path while
* keeping the vehicle inside a corridor of a certain width around the path.
*
* As long as the vehicle is inside the corridor (its distance to the path is smaller than or
* equal to {@link ConstrainedFollowPathBehavior#radius}), the behavior produces the same force as
* {@link FollowPathBehavior}: it seeks the current waypoint and switches to the next one once the
* vehicle comes closer than {@link ConstrainedFollowPathBehavior#nextWaypointDistance}.
*
* When the vehicle leaves the corridor (its distance is strictly greater than the radius), the
* longitudinal pull towards the current waypoint is dropped. The behavior instead seeks the closest
* point on the path so the vehicle is pulled straight back into the corridor. A position exactly on
* the corridor boundary still follows the path.
*
* @augments SteeringBehavior
*/
class ConstrainedFollowPathBehavior extends SteeringBehavior {

	/**
	* Constructs a new constrained follow path behavior.
	*
	* @param {Path} path - The path to follow.
	* @param {Number} nextWaypointDistance - The distance the agent seeks for the next waypoint.
	* @param {Number} radius - Defines the width of the corridor around the path. The vehicle can move freely within this radius around the path.
	* @param {Number} predictionFactor - Determines how far the behavior predicts the movement of the vehicle.
	*/
	constructor( path = new Path(), nextWaypointDistance = 1, radius = 2, predictionFactor = 1 ) {

		super();

		/**
		* The path to follow.
		* @type {Path}
		*/
		this.path = path;

		/**
		* The distance the agent seeks for the next waypoint.
		* @type {Number}
		* @default 1
		*/
		this.nextWaypointDistance = nextWaypointDistance;

		/**
		* Defines the width of the corridor around the path. With a smaller radius, the vehicle will
		* have to follow the path more closely. A position exactly on the corridor boundary is still
		* considered inside the corridor.
		* @type {Number}
		* @default 2
		*/
		this.radius = radius;

		/**
		* Determines how far the behavior predicts the movement of the vehicle.
		* @type {Number}
		* @default 1
		*/
		this.predictionFactor = predictionFactor;

		// internal behaviors

		this._arrive = new ArriveBehavior();
		this._seek = new SeekBehavior();

	}

	/**
	* Calculates the steering force for a single simulation step.
	*
	* @param {Vehicle} vehicle - The game entity the force is produced for.
	* @param {Vector3} force - The force/result vector.
	* @param {Number} delta - The time delta.
	* @return {Vector3} The force/result vector.
	*/
	calculate( vehicle, force /*, delta */ ) {

		const path = this.path;

		// predicted future position

		translation.copy( vehicle.velocity ).multiplyScalar( this.predictionFactor );
		predictedPosition.addVectors( vehicle.position, translation );

		// compute the closest point on the path (normal point) together with its distance.
		// the normal point is computed by projecting the predicted position of the vehicle
		// onto each line segment of the path.

		let minDistanceSq = Infinity;

		let l = path._waypoints.length;

		// handle looped paths differently since they have one line segment more

		l = ( path.loop === true ) ? l : l - 1;

		for ( let i = 0; i < l; i ++ ) {

			lineSegment.from = path._waypoints[ i ];

			// the last waypoint needs to be handled differently for a looped path.
			// connect the last point with the first one in order to create the last line segment

			if ( path.loop === true && i === ( l - 1 ) ) {

				lineSegment.to = path._waypoints[ 0 ];

			} else {

				lineSegment.to = path._waypoints[ i + 1 ];

			}

			lineSegment.closestPointToPoint( predictedPosition, true, normalPoint );

			const distanceSq = predictedPosition.squaredDistanceTo( normalPoint );

			if ( distanceSq < minDistanceSq ) {

				minDistanceSq = distanceSq;
				closestNormalPoint.copy( normalPoint );

			}

		}

		// a position exactly on the corridor boundary is still considered inside the corridor,
		// so the strict greater-than comparison keeps the boundary case on the path.

		const outsideCorridor = minDistanceSq > ( this.radius * this.radius );

		if ( outsideCorridor && path._waypoints.length > 1 ) {

			// outside of the corridor: drop the waypoint pull and steer straight towards the
			// closest point on the path in order to get back into the corridor.

			this._seek.target = closestNormalPoint;
			this._seek.calculate( vehicle, force );

			return force;

		}

		// inside of the corridor: follow the path like FollowPathBehavior.
		// an empty path has no active waypoint, so there is no force to produce.

		if ( path._waypoints.length === 0 ) return force;

		// calculate distance in square space from current waypoint to vehicle

		const distanceSq = path.current().squaredDistanceTo( vehicle.position );

		// move to next waypoint if close enough to current target

		if ( distanceSq < ( this.nextWaypointDistance * this.nextWaypointDistance ) ) {

			path.advance();

		}

		const target = path.current();

		if ( path.finished() === true ) {

			this._arrive.target = target;
			this._arrive.calculate( vehicle, force );

		} else {

			this._seek.target = target;
			this._seek.calculate( vehicle, force );

		}

		return force;

	}

	/**
	* Transforms this instance into a JSON object.
	*
	* @return {Object} The JSON object.
	*/
	toJSON() {

		const json = super.toJSON();

		json.path = this.path.toJSON();
		json.nextWaypointDistance = this.nextWaypointDistance;
		json.radius = this.radius;
		json.predictionFactor = this.predictionFactor;

		return json;

	}

	/**
	* Restores this instance from the given JSON object.
	*
	* @param {Object} json - The JSON object.
	* @return {ConstrainedFollowPathBehavior} A reference to this behavior.
	*/
	fromJSON( json ) {

		super.fromJSON( json );

		this.path.fromJSON( json.path );
		this.nextWaypointDistance = json.nextWaypointDistance;
		this.radius = json.radius;
		this.predictionFactor = json.predictionFactor;

		return this;

	}

}

export { ConstrainedFollowPathBehavior };
