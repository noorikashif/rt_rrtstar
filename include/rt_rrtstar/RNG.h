/*********************************************************************
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2008, Willow Garage, Inc.
 *  All rights reserved.
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions
 *  are met:
 *
 *   * Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 *   * Redistributions in binary form must reproduce the above
 *     copyright notice, this list of conditions and the following
 *     disclaimer in the documentation and/or other materials provided
 *     with the distribution.
 *   * Neither the name of the Willow Garage nor the names of its
 *     contributors may be used to endorse or promote products derived
 *     from this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 *  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 *  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 *  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 *  COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 *  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 *  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 *  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 *  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 *  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 *  ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *  POSSIBILITY OF SUCH DAMAGE.
 *********************************************************************/

/* Author: Ioan Sucan, Jonathan Gammell */

#ifndef OMPL_UTIL_RANDOM_NUMBERS_
#define OMPL_UTIL_RANDOM_NUMBERS_

#include <memory>
#include <random>
#include <cassert>
#include <cstdint>
#include <algorithm>

#include <mutex>
#include <memory>
#include <boost/math/constants/constants.hpp>
#include <boost/scoped_ptr.hpp>
#include <boost/random/uniform_on_sphere.hpp>
#include <boost/random/variate_generator.hpp>

// namespace
// {
class RNGSeedGenerator
{
public:
    RNGSeedGenerator()
        : firstSeed_(std::chrono::duration_cast<std::chrono::microseconds>(
                         std::chrono::system_clock::now() - std::chrono::system_clock::time_point::min())
                         .count()),
          sGen_(firstSeed_), sDist_(1, 1000000000)
    {
    }

    std::uint_fast32_t firstSeed()
    {
        std::lock_guard<std::mutex> slock(rngMutex_);
        return firstSeed_;
    }

    void setSeed(std::uint_fast32_t seed)
    {
        std::lock_guard<std::mutex> slock(rngMutex_);
        if (seed > 0)
        {
            if (someSeedsGenerated_)
            {
                std::cerr << "Random number generation already started. Changing seed now will not lead to "
                             "deterministic sampling."
                          << std::endl;
            }
            else
            {
                // In this case, since no seeds have been generated yet, so we remember this seed as the first one.
                firstSeed_ = seed;
            }
        }
        else
        {
            if (someSeedsGenerated_)
            {
                std::cerr << "Random generator seed cannot be 0. Ignoring seed." << std::endl;
                return;
            }
            std::cerr << "Random generator seed cannot be 0. Using 1 instead." << std::endl;
            seed = 1;
        }
        sGen_.seed(seed);
    }

    std::uint_fast32_t nextSeed()
    {
        std::lock_guard<std::mutex> slock(rngMutex_);
        someSeedsGenerated_ = true;
        return sDist_(sGen_);
    }

private:
    bool someSeedsGenerated_{false};
    std::uint_fast32_t firstSeed_;
    std::mutex rngMutex_;
    std::ranlux24_base sGen_;
    std::uniform_int_distribution<> sDist_;
};

std::once_flag g_once;
boost::scoped_ptr<RNGSeedGenerator> g_RNGSeedGenerator;

void initRNGSeedGenerator()
{
    g_RNGSeedGenerator.reset(new RNGSeedGenerator());
}

RNGSeedGenerator &getRNGSeedGenerator()
{
    std::call_once(g_once, &initRNGSeedGenerator);
    return *g_RNGSeedGenerator;
}
// } // namespac
class RNG
{
public:
    /** \brief Constructor. Always sets a different random seed */
    RNG() : localSeed_(getRNGSeedGenerator().nextSeed()), generator_(localSeed_)
    {
    }

    /** \brief Constructor. Set to the specified instance seed. */
    RNG(std::uint_fast32_t localSeed) : localSeed_(localSeed), generator_(localSeed_)
    {
    }

    /** \brief Generate a random real between 0 and 1 */
    double uniform01()
    {
        return uniDist_(generator_);
    }

    /** \brief Generate a random real within given bounds: [\e lower_bound, \e upper_bound) */
    double uniformReal(double lower_bound, double upper_bound)
    {
        assert(lower_bound <= upper_bound);
        return (upper_bound - lower_bound) * uniDist_(generator_) + lower_bound;
    }

    /** \brief Generate a random integer within given bounds: [\e lower_bound, \e upper_bound] */
    int uniformInt(int lower_bound, int upper_bound)
    {
        auto r = (int)floor(uniformReal((double)lower_bound, (double)(upper_bound) + 1.0));
        return (r > upper_bound) ? upper_bound : r;
    }

    /** \brief Generate a random boolean */
    bool uniformBool()
    {
        return uniDist_(generator_) <= 0.5;
    }

    /** \brief Generate a random real using a normal distribution with mean 0 and variance 1 */
    double gaussian01()
    {
        return normalDist_(generator_);
    }

    /** \brief Generate a random real using a normal distribution with given mean and variance */
    double gaussian(double mean, double stddev)
    {
        return normalDist_(generator_) * stddev + mean;
    }

    
    /** \brief Set the seed used to generate the seeds of each RNG instance. Use this
        function to ensure the same sequence of random numbers is generated across multiple instances of RNG. */
    static void setSeed(std::uint_fast32_t seed)
    {
        getRNGSeedGenerator().setSeed(seed);
    }

    /** \brief Get the seed used to generate the seeds of each RNG instance.
        Passing the returned value to setSeed() at a subsequent execution of the code will ensure deterministic
        (repeatable) behaviour across multiple instances of RNG. Useful for debugging. */
    static std::uint_fast32_t getSeed()
    {
        return getRNGSeedGenerator().firstSeed();
    }

    /** \brief Set the seed used for the instance of a RNG. Use this function to ensure that an instance of
        an RNG generates the same deterministic sequence of numbers. This function resets the member generators*/
    void setLocalSeed(std::uint_fast32_t localSeed)
    {
        // Store the seed
        localSeed_ = localSeed;

        // Change the generator's seed
        generator_.seed(localSeed_);

        // Reset the distributions used by the variate generators, as they can cache values
        uniDist_.reset();
        normalDist_.reset();
        
    }

    /** \brief Get the seed used for the instance of a RNG. Passing the returned value to the setInstanceSeed()
        of another RNG will assure that the two objects generate the same sequence of numbers.
        Useful for comparing different settings of a planner while maintaining the same stochastic behaviour,
        assuming that every "random" decision made by the planner is made from the same RNG. */
    std::uint_fast32_t getLocalSeed() const
    {
        return localSeed_;
    }

    /** \brief randomly rearrange elements in the range [first, last) */
    template <class RandomAccessIterator>
    void shuffle(RandomAccessIterator first, RandomAccessIterator last)
    {
        std::shuffle(first, last, generator_);
    }

private:
    /** \brief The seed used for the instance of a RNG */
    std::uint_fast32_t localSeed_;
    std::mt19937 generator_;
    std::uniform_real_distribution<> uniDist_{0, 1};
    std::normal_distribution<> normalDist_{0, 1};
};

#endif
