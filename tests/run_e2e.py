import os
import sys
import unittest

def run_tests():
    # Programmatically add the project root to sys.path to ensure correct imports
    project_root = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
    if project_root not in sys.path:
        sys.path.insert(0, project_root)
        
    # Discover tests in the 'tests' directory matching 'test_e2e_*.py'
    start_dir = os.path.dirname(os.path.abspath(__file__))
    loader = unittest.TestLoader()
    suite = loader.discover(start_dir, pattern='test_e2e_*.py')
    
    # Run the tests using the standard test runner
    runner = unittest.TextTestRunner(verbosity=2)
    result = runner.run(suite)
    
    print("\n" + "=" * 40)
    print("E2E Test Suite Execution Summary")
    print("=" * 40)
    print(f"Total Tests run: {result.testsRun}")
    print(f"Errors:          {len(result.errors)}")
    print(f"Failures:        {len(result.failures)}")
    print(f"Skipped:         {len(result.skipped)}")
    print("=" * 40)
    
    # Exit with 0 if no tests failed/errored, even if some/all were skipped.
    # Exit with 1 if there were any failures or errors.
    if result.errors or result.failures:
        sys.exit(1)
    else:
        sys.exit(0)

if __name__ == '__main__':
    run_tests()
