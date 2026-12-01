/**
 * @author Mugen87
 */

const expect = require( 'chai' ).expect;
const YUKA = require( '../../../../build/yuka.js' );
const SteeringJSONs = require( '../../../files/SteeringJSONs.js' );

const ConstrainedFollowPathBehavior = YUKA.ConstrainedFollowPathBehavior;
const ArriveBehavior = YUKA.ArriveBehavior;
const SeekBehavior = YUKA.SeekBehavior;
const Path = YUKA.Path;
const Vector3 = YUKA.Vector3;
const Vehicle = YUKA.Vehicle;

describe( 'ConstrainedFollowPathBehavior', function () {

	describe( '#constructor()', function () {

		it( 'should create an object with correct default values', function () {

			const behavior = new ConstrainedFollowPathBehavior();
			expect( behavior ).to.have.a.property( 'path' ).that.is.an.instanceof( Path );
			expect( behavior ).to.have.a.property( 'nextWaypointDistance' ).that.is.equal( 1 );
			expect( behavior ).to.have.a.property( 'radius' ).that.is.equal( 2 );
			expect( behavior ).to.have.a.property( 'predictionFactor' ).that.is.equal( 1 );
			expect( behavior ).to.have.a.property( '_arrive' ).that.is.an.instanceof( ArriveBehavior );
			expect( behavior ).to.have.a.property( '_seek' ).that.is.an.instanceof( SeekBehavior );

		} );

		it( 'should apply the parameters to the new object', function () {

			const path = new Path();
			const behavior = new ConstrainedFollowPathBehavior( path, 3, 4, 2 );
			expect( behavior.path ).to.equal( path );
			expect( behavior.nextWaypointDistance ).to.equal( 3 );
			expect( behavior.radius ).to.equal( 4 );
			expect( behavior.predictionFactor ).to.equal( 2 );

		} );

	} );

	describe( '#calculate()', function () {

		// shared setup representing the three-segment path used by the example:
		// (0,0,0) -> (0,0,10) -> (6,0,10), switch distance 1, corridor radius 2

		function createPath() {

			const path = new Path();
			path.add( new Vector3( 0, 0, 0 ) );
			path.add( new Vector3( 0, 0, 10 ) );
			path.add( new Vector3( 6, 0, 10 ) );
			return path;

		}

		it( 'should produce the on-path force while the vehicle is inside the corridor', function () {

			const path = createPath();
			const behavior = new ConstrainedFollowPathBehavior( path, 1, 2 );

			const vehicle = new Vehicle();
			vehicle.position.set( 0, 0, 0.5 );
			vehicle.maxSpeed = 1;
			const force = new Vector3();

			behavior.calculate( vehicle, force );

			expect( force ).to.deep.equal( { x: 0, y: 0, z: 1 } );

		} );

		it( 'should switch to the next waypoint within the switch distance and keep following the path', function () {

			const path = createPath();
			const behavior = new ConstrainedFollowPathBehavior( path, 1, 2 );

			const vehicle = new Vehicle();
			vehicle.position.set( 0, 0, 0.5 );
			vehicle.maxSpeed = 1;
			const force = new Vector3();

			behavior.calculate( vehicle, force );

			// distance to the origin is 0.5 (< switch distance 1), so the active waypoint
			// becomes (0,0,10) and the force points straight towards it

			expect( path.current() ).to.deep.equal( new Vector3( 0, 0, 10 ) );
			expect( force ).to.deep.equal( { x: 0, y: 0, z: 1 } );

		} );

		it( 'should still seek the first waypoint at exactly the switch distance', function () {

			const path = createPath();
			const behavior = new ConstrainedFollowPathBehavior( path, 1, 2 );

			const vehicle = new Vehicle();
			vehicle.position.set( 0, 0, 1 );
			vehicle.maxSpeed = 1;
			const force = new Vector3();

			behavior.calculate( vehicle, force );

			// distance to the origin is exactly 1, so no waypoint switch happens

			expect( path.current() ).to.deep.equal( new Vector3( 0, 0, 0 ) );
			expect( force ).to.deep.equal( { x: 0, y: 0, z: - 1 } );

		} );

		it( 'should keep following the current waypoint on the corridor boundary', function () {

			const path = createPath();
			const behavior = new ConstrainedFollowPathBehavior( path, 1, 2 );

			const vehicle = new Vehicle();
			vehicle.position.set( 2, 0, 0.5 );
			vehicle.maxSpeed = 1;
			const force = new Vector3();

			behavior.calculate( vehicle, force );

			expect( path.current() ).to.deep.equal( new Vector3( 0, 0, 0 ) );
			expect( force.x ).to.closeTo( - 0.9701425001453319, 1e-12 );
			expect( force.y ).to.equal( 0 );
			expect( force.z ).to.closeTo( - 0.24253562503633297, 1e-12 );

		} );

		it( 'should pull straight back to the path when strictly outside the corridor', function () {

			const path = createPath();
			const behavior = new ConstrainedFollowPathBehavior( path, 1, 2 );

			const vehicle = new Vehicle();
			vehicle.position.set( 3, 0, 0.5 );
			vehicle.maxSpeed = 1;
			const force = new Vector3();

			behavior.calculate( vehicle, force );

			expect( force ).to.deep.equal( { x: - 1, y: 0, z: 0 } );

		} );

		it( 'should produce identical readings when a position is visited repeatedly', function () {

			const path = createPath();
			const behavior = new ConstrainedFollowPathBehavior( path, 1, 2 );

			const vehicle = new Vehicle();
			vehicle.maxSpeed = 1;
			const force = new Vector3();

			function readingAt( x, z ) {

				path.reset();
				vehicle.position.set( x, 0, z );
				force.set( 0, 0, 0 );
				behavior.calculate( vehicle, force );
				return force.clone();

			}

			const inside = readingAt( 0, 0.5 );
			readingAt( 3, 0.5 );
			const insideAgain = readingAt( 0, 0.5 );

			expect( inside ).to.deep.equal( insideAgain );
			expect( insideAgain ).to.deep.equal( { x: 0, y: 0, z: 1 } );

			const outside = readingAt( 3, 0.5 );
			expect( outside ).to.deep.equal( { x: - 1, y: 0, z: 0 } );

			const boundary = readingAt( 2, 0.5 );
			expect( boundary.x ).to.closeTo( - 0.9701425001453319, 1e-12 );
			expect( boundary.z ).to.closeTo( - 0.24253562503633297, 1e-12 );

		} );

		it( 'should produce no force if the path is empty', function () {

			const behavior = new ConstrainedFollowPathBehavior( new Path(), 1, 2 );

			const vehicle = new Vehicle();
			vehicle.position.set( 3, 0, 0 );
			const force = new Vector3();

			behavior.calculate( vehicle, force );

			expect( force ).to.deep.equal( { x: 0, y: 0, z: 0 } );

		} );

	} );

	describe( '#toJSON()', function () {

		it( 'should serialize this instance to a JSON object', function () {

			const path = new Path();
			const behavior = new ConstrainedFollowPathBehavior( path, 2, 3, 4 );
			const json = behavior.toJSON();

			expect( json ).to.deep.equal( SteeringJSONs.ConstrainedFollowPathBehavior );

		} );

	} );

	describe( '#fromJSON()', function () {

		it( 'should deserialize this instance from the given JSON object', function () {

			const path = new Path();
			const behavior1 = new ConstrainedFollowPathBehavior( path, 2, 3, 4 );
			const behavior2 = new ConstrainedFollowPathBehavior().fromJSON( SteeringJSONs.ConstrainedFollowPathBehavior );

			expect( behavior1 ).to.deep.equal( behavior2 );

		} );

	} );

} );
